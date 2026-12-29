//! CORE1R (ruling 61 (e), blocker 69): a program that launches core 1 is
//! reported unsupported, never run on one core.
//!
//! References: RP2040 Datasheet release 14 (build 23a2d62c06e7) 2.8.2
//! p.132-133 (the launch sequence `0, 0, 1, VTOR, SP, entry` through the
//! inter-core FIFOs, each word echoed by core 1's bootrom), 2.3.1.4 p.30-31
//! and Tables 37-39 p.52-53 (FIFO_ST VLD/RDY/WOF/ROE, FIFO_WR, FIFO_RD),
//! Table 199 p.167 (PSM FRCE_OFF.proc1); pico-sdk 2.1.1
//! `src/rp2_common/pico_multicore/multicore.c` (`multicore_launch_core1_raw`
//! sends the datasheet's sequence; `multicore_reset_core1` pops the 0 core 1
//! pushes once let out of reset).
//!
//! The assertions read the stop through `Debug`, so this file compiles on the
//! base commit for the fail-first run.

use super::board::PicoBoard;
use super::*;

const RAM: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_1000;
const STACK: u32 = 0x2000_8000;
const SIO_FIFO_ST: u32 = 0xd000_0050;
const SIO_FIFO_WR: u32 = 0xd000_0054;
const SIO_FIFO_RD: u32 = 0xd000_0058;
const PSM_FRCE_OFF: u32 = 0x4001_0004;

/// The datasheet's 2.8.2 procedure, hand-assembled (Thumb): for each word of
/// the table, drain the RX FIFO and SEV before a 0, push the word, pop the
/// reply, BKPT #2 on a wrong echo; BKPT #1 once all six went through.
const LAUNCH: [u16; 28] = [
    0x4c0c, // 0  LDR r4, =SIO_BASE
    0xa50d, // 1  ADR r5, table
    0x2606, // 2  MOVS r6, #6
    0x6828, // 3  loop: LDR r0, [r5]
    0x2800, // 4  CMP r0, #0
    0xd105, // 5  BNE push
    0x6d21, // 6  drain: LDR r1, [r4, #0x50] (FIFO_ST)
    0x0849, // 7  LSRS r1, r1, #1 (VLD into C)
    0xd301, // 8  BCC sev
    0x6da1, // 9  LDR r1, [r4, #0x58] (FIFO_RD)
    0xe7fa, // 10 B drain
    0xbf40, // 11 sev: SEV
    0x6560, // 12 push: STR r0, [r4, #0x54] (FIFO_WR)
    0x6d21, // 13 pop: LDR r1, [r4, #0x50]
    0x0849, // 14 LSRS r1, r1, #1
    0xd3fc, // 15 BCC pop
    0x6da1, // 16 LDR r1, [r4, #0x58]
    0x4281, // 17 CMP r1, r0
    0xd104, // 18 BNE fail
    0x3504, // 19 ADDS r5, #4
    0x3e01, // 20 SUBS r6, #1
    0xd1ec, // 21 BNE loop
    0xbe01, // 22 BKPT #1
    0xbf00, // 23 NOP
    0xbe02, // 24 fail: BKPT #2
    0xbf00, // 25 NOP
    0x0000, 0xd000, // 26 SIO_BASE
];
const ENTRY: u32 = 0x1000_0101;
const LAUNCH_SP: u32 = 0x2004_1000;

fn machine(code: &[u16], table: &[u32]) -> Rp2040 {
    let mut m = Rp2040::new();
    let mut o = (CODE - RAM) as usize;
    for h in code {
        m.sram[o..o + 2].copy_from_slice(&h.to_le_bytes());
        o += 2;
    }
    for w in table {
        m.sram[o..o + 4].copy_from_slice(&w.to_le_bytes());
        o += 4;
    }
    m.cpu.vtor = RAM;
    m.cpu.r[15] = CODE;
    m.cpu.set_sp(STACK);
    m
}

fn run(m: &mut Rp2040, steps: usize) -> String {
    for _ in 0..steps {
        m.step();
        if m.stop.is_some() {
            break;
        }
    }
    format!("{:?}", m.stop)
}

#[test]
fn a_datasheet_launch_sequence_stops_with_core1_launch() {
    let mut m = machine(&LAUNCH, &[0, 0, 1, RAM, LAUNCH_SP, ENTRY]);
    let stop = run(&mut m, 10_000);
    assert_eq!(stop, format!("Some(Core1Launch {{ entry: {ENTRY}, sp: {LAUNCH_SP}, vtor: {RAM} }})"));
    // Halted on the entry word's write (the last STR), echoes of the first
    // five consumed by core 0.
    assert_eq!(m.cpu.r[15], CODE + 2 * 13);
}

#[test]
fn fifo_status_reads_empty_ready_and_the_bootrom_echoes() {
    // Table 37 reset: VLD 0, RDY 1. A non-launch word is echoed back (core 1's
    // bootrom answers every word, 2.8.2); a read when empty sets ROE, cleared
    // by a write to FIFO_ST (2.3.1.4 p.31).
    let mut m = machine(&[0xbf00; 4], &[]);
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0b10);
    m.write_u32(SIO_FIFO_WR, 0x1234_5678);
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0b11);
    assert_eq!(m.read_u32(SIO_FIFO_RD), 0x1234_5678);
    m.read_u32(SIO_FIFO_RD);
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0b1010);
    m.write_u32(SIO_FIFO_ST, 0);
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0b10);
    assert_eq!(format!("{:?}", m.stop), "None");
}

#[test]
fn core1_let_out_of_reset_pushes_a_zero() {
    // pico-sdk multicore_reset_core1: set FRCE_OFF.proc1, clear it, pop the 0
    // core 1's bootrom pushes (Table 199 p.167: bit 16).
    let mut m = machine(&[0xbf00; 4], &[]);
    m.write_u32(PSM_FRCE_OFF, 1 << 16);
    assert_eq!(m.read_u32(SIO_FIFO_ST) & 1, 0, "nothing while held");
    m.write_u32(PSM_FRCE_OFF, 0);
    assert_eq!(m.read_u32(SIO_FIFO_ST) & 1, 1);
    assert_eq!(m.read_u32(SIO_FIFO_RD), 0);
}

#[test]
fn micropython_start_new_thread_stops_with_core1_launch() {
    let rom = super::r7_tests::bootrom();
    let uf2 = std::fs::read(super::r7_tests::repo_file("test/fixtures/firmware/pico-micropython.uf2")).unwrap();
    let mut b = PicoBoard::new(&rom, &uf2);
    let script = "import _thread, time\ndef f():\n    while True:\n        time.sleep_ms(1)\n_thread.start_new_thread(f, ())\nprint('main')\n";
    b.set_script(script.as_bytes(), 100_000.0);
    let mut stop = String::from("none by 3 s");
    while b.nanos() < 3e9 {
        let end = b.nanos() + 1e6;
        if let super::board::Stop::Halt(h) = b.run(end) {
            stop = format!("{h:?} at {} ns", b.nanos());
            break;
        }
    }
    eprintln!("CORE1R stop: {stop}");
    assert!(stop.starts_with("Core1Launch"), "{stop}");
    let serial = String::from_utf8_lossy(&b.take_serial(f64::INFINITY).into_iter().map(|(_, c)| c).collect::<Vec<u8>>()).into_owned();
    assert!(!serial.contains("main"), "the main thread went on: {serial}");
}

#[test]
fn engine_message_starts_with_the_reason() {
    assert!(super::host::CORE1_LAUNCH_REASON == "pico-core1-launch");
}


/// The launch through the engine: the Pico's evaluation at the launch's
/// instant fails the advance with `CORE1_LAUNCH_REASON` first (`-4`, as the
/// bench supply's mid-run decline), which the host maps to
/// `mid-run:pico-core1-launch`. The board image is LAUNCH and its table
/// (position-independent), as r7_kernel_tests' ECHO image.
#[cfg(feature = "avr")]
#[test]
fn the_engine_advance_fails_with_the_core1_launch_reason() {
    use crate::engine::Engine;
    use crate::kinds;
    use crate::program::{Device, Options, PinRecord, Program};
    let pin = |node: usize| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
    let dev = |kind: u32, ci: usize, pins: &[usize], params: Vec<f64>| Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] };
    let mut halves: Vec<u16> = LAUNCH.to_vec();
    for w in [0, 0, 1, RAM, LAUNCH_SP, ENTRY] {
        halves.push(w as u16);
        halves.push((w >> 16) as u16);
    }
    let words: Vec<u32> = halves.chunks(2).map(|c| u32::from(c[0]) | (u32::from(c[1]) << 16)).collect();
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
    let err = e.advance(1e-3).expect_err("the launch fails the run");
    assert_eq!(err.code, -4);
    assert!(err.message.starts_with("pico-core1-launch: "), "{}", err.message);
    // Failed again at the same instant, never run past it on one core.
    let again = e.advance(1e-3).expect_err("still failing");
    assert!(again.message.starts_with("pico-core1-launch: "), "{}", again.message);
}
