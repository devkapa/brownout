//! PICO2C-G (blocker 74): AIRCR.SYSRESETREQ resets the issuing core only.
//!
//! References (none is classic, which has no RP2040 reset): RP2040
//! Datasheet (build 17/12/2026), "p." the printed page:
//! - 2.4.2.9 p.71: "The NVIC only resets the Cortex-M0+ processor core (not
//!   the Debug or PMU)"; each core has its own NVIC (2.3.2 p.64), so a
//!   request resets the core that wrote it (review R-B);
//! - Table 108 p.89 (M0PLUS AIRCR, offset 0xed0c): bit 2 SYSRESETREQ; "write
//!   0x05FA to VECTKEY, otherwise the write is ignored";
//! - 2.8.1.1 p.131 and pico-bootrom-rp2040 `bootrom/bootrom_rt0.S`: a
//!   restarted core 0 takes the watchdog-boot vector (scratch4-7); 2.8.2
//!   p.132 and `wait_for_vector`: a restarted core 1 runs its ROM, which
//!   pushes a 0 to core 0 and waits for a launch.
//!
//! The image is `reset_tests.s` (assembly and build commands there).
//! Everything here compiles on the base commit, for the fail-first run.

use super::board::{PicoBoard, Stop as BoardStop};
use super::*;

const RAM: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_1000;
const STACK: u32 = 0x2000_8000;
const VARS: u32 = 0x2000_3000;
const BOOTS: u32 = VARS;
const C1_COUNT: u32 = VARS + 4;
const C1_WROTE: u32 = VARS + 8;
const IDLE: u32 = VARS + 0xc;
const MODE: u32 = VARS + 0x10;
const AIRCR_VALUE: u32 = VARS + 0x14;
const SYSRESETREQ: u32 = 0x05fa_0004;
const TIMER_INTE: u32 = 0x4005_4038;
const SIO_FIFO_ST: u32 = 0xd000_0050;
const SIO_FIFO_RD: u32 = 0xd000_0058;
const MAGIC: u32 = 0xb007_c0d3;

const IMAGE: &[u32] = &[
    0x68384f2f, 0x60383001, 0x492f4d2e, 0x4b2f61e9, 0x405a424a, 0x492e622a, 0x62ab6269, 0xd10f2801,
    0x2e00693e, 0x4c2bd009, 0x08496d21, 0x6da1d3fc, 0xf000a51d, 0x2e02f809, 0x6979d002, 0x60014826,
    0x300168f8, 0xe7fb60f8, 0x461d462b, 0x68282606, 0xd1052800, 0x08496d21, 0x6da1d301, 0xbf40e7fa,
    0x08896d21, 0x6560d3fc, 0x6d21bf40, 0xd2010849, 0xe7fabf20, 0x42816da1, 0x3504d1e7, 0xd1e63e01,
    0x693e4f0f, 0x4f0e4770, 0x2e02693e, 0x68b8d107, 0xd1042800, 0x60b82001, 0x480f6979, 0x68786001,
    0x60783001, 0x46c0e7fb, 0x00000000, 0x00000000, 0x00000001, 0x20000000, 0x20041000, 0x20001087,
    0x20003000, 0x40058000, 0xb007c0d3, 0x20001001, 0x20008000, 0xd0000000, 0xe000ed0c,
];

fn load(m: &mut Rp2040, mode: u32, aircr: u32) {
    let mut o = (CODE - RAM) as usize;
    for w in IMAGE {
        m.sram[o..o + 4].copy_from_slice(&w.to_le_bytes());
        o += 4;
    }
    m.write_u32(MODE, mode);
    m.write_u32(AIRCR_VALUE, aircr);
    m.cpu.vtor = RAM;
    m.cpu.r[15] = CODE;
    m.cpu.set_sp(STACK);
}

/// A bare machine (core 0 only) running the image in MODE 0.
fn machine(aircr: u32) -> Rp2040 {
    let mut m = Rp2040::new();
    load(&mut m, 0, aircr);
    m
}

/// A board with the boot ROM (core 1 boots it to its wait) and the image.
fn board(mode: u32, aircr: u32) -> PicoBoard {
    let mut m = Rp2040::new();
    m.load_bootrom(&super::r7_tests::bootrom());
    load(&mut m, mode, aircr);
    PicoBoard::from_machine(m)
}

fn run_bare(m: &mut Rp2040, nanos: f64) {
    while m.stop.is_none() && m.clock.nanos < nanos {
        m.step();
    }
}

fn run_to(b: &mut PicoBoard, end: f64) -> String {
    loop {
        match b.advance(end, false) {
            BoardStop::Deadline => return "Deadline".into(),
            BoardStop::Halt(h) => return format!("{h:?}"),
            _ => {}
        }
    }
}

#[test]
fn sysresetreq_restarts_core0_and_resets_no_peripheral() {
    let mut m = machine(SYSRESETREQ);
    m.write_u32(TIMER_INTE, 0xf);
    run_bare(&mut m, 1e5);
    assert_eq!(format!("{:?}", m.stop), "None");
    assert_eq!(m.read_u32(BOOTS), 2, "core 0 restarted once (boot 2 does not request)");
    assert!(m.read_u32(IDLE) > 100);
    assert_eq!(m.read_u32(TIMER_INTE), 0xf, "the TIMER is not reset (2.4.2.9 p.71)");
    let wd = &m.periph.watchdog;
    assert_eq!(wd.reason, 0, "no watchdog REASON (Table 569 p.523)");
    assert_eq!(wd.scratch[4], MAGIC, "boot 2 wrote the vector again after the ROM zeroed it");
    assert_eq!(m.cpu.sp_main() & !7, STACK & !7);
}

#[test]
fn an_aircr_write_without_the_key_or_the_bit_is_ignored() {
    // Table 108 p.89: a VECTKEY other than 0x05FA ignores the write.
    for aircr in [0x0000_0004, 0x05fb_0004, 0x05fa_0000] {
        let mut m = machine(aircr);
        run_bare(&mut m, 1e5);
        assert_eq!(format!("{:?}", m.stop), "None");
        assert_eq!(m.read_u32(BOOTS), 1, "{aircr:#x}");
        assert!(m.read_u32(IDLE) > 100);
    }
}

#[test]
fn core0_sysresetreq_leaves_core1_running() {
    let mut b = board(1, SYSRESETREQ);
    assert_eq!(run_to(&mut b, 0.3e6), "Deadline");
    assert_eq!(b.m.read_u32(BOOTS), 2, "core 0 restarted");
    let c1 = b.m.read_u32(C1_COUNT);
    assert!(c1 > 100, "core 1 was launched: {c1}");
    assert_eq!(run_to(&mut b, 0.4e6), "Deadline");
    assert!(b.m.read_u32(C1_COUNT) > c1 + 1000, "core 1 runs on");
    assert!(b.m.read_u32(IDLE) > 1000, "core 0 idles");
    b.m.switch_to(0);
    assert_eq!(b.m.read_u32(SIO_FIFO_ST) & 1, 0, "core 1's ROM did not run again (no handshake 0)");
}

#[test]
fn core1_sysresetreq_reboots_core1_only() {
    let mut b = board(2, SYSRESETREQ);
    assert_eq!(run_to(&mut b, 0.3e6), "Deadline");
    assert_eq!(b.m.read_u32(C1_WROTE), 1, "core 1 wrote AIRCR");
    let c1 = b.m.read_u32(C1_COUNT);
    let idle = b.m.read_u32(IDLE);
    assert_eq!(run_to(&mut b, 0.4e6), "Deadline");
    assert_eq!(b.m.read_u32(C1_COUNT), c1, "core 1 is back in its ROM's wait");
    assert_eq!(b.m.read_u32(BOOTS), 1, "core 0 was not reset");
    assert!(b.m.read_u32(IDLE) > idle + 1000, "core 0 runs on");
    b.m.switch_to(0);
    assert_eq!(b.m.read_u32(SIO_FIFO_ST) & 1, 1, "core 1's ROM pushed its 0 (wait_for_vector)");
    assert_eq!(b.m.read_u32(SIO_FIFO_RD), 0);
}

// ---- part d: a line still high is pending again in the restarted core ----
//
// Arm Cortex-M0+ Devices Generic User Guide, ARM DUI 0662B (ID011713),
// 4.2.6 "Level-sensitive and pulse interrupts", its "Hardware and software
// control of interrupts" list, p.4-6: a peripheral interrupt becomes
// pending when "The NVIC detects that the interrupt signal is asserted and
// the corresponding interrupt is not active". A processor reset clears the NVIC (ISPR resets
// to 0, Table 95 p.82) and leaves nothing active, so a line still high is
// pending again at once. The RP2040 NVIC takes level-sensitive lines
// (2.4.2.3 p.68); TIMER INTF forces INTS ("Interrupt status after masking
// & forcing", Table 564 p.519 and the INTS register after it), holding
// TIMER_IRQ_0 high through a reset that does not reset the TIMER.

const TIMER_INTF: u32 = 0x4005_403c;
const PSM_WDSEL: u32 = 0x4001_0008;
const WATCHDOG_CTRL: u32 = 0x4005_8000;

#[test]
fn a_line_held_high_is_pending_again_in_a_restarted_core0() {
    // Through SYSRESETREQ.
    let mut m = machine(SYSRESETREQ);
    m.write_u32(TIMER_INTF, 1);
    run_bare(&mut m, 1e5);
    assert_eq!(m.read_u32(BOOTS), 2);
    assert_eq!(m.cpu.pending_interrupts, 1, "TIMER_IRQ_0 pending again, nothing else");
    // Through a watchdog reset that restarts the cores but keeps the TIMER
    // (PSM SIO: after RESETS in the sequence, 2.13.4 p.166).
    let mut m = machine(0);
    m.write_u32(TIMER_INTF, 1);
    run_bare(&mut m, 1e4);
    m.write_u32(PSM_WDSEL, 1 << 14);
    m.write_u32(WATCHDOG_CTRL, 1 << 31);
    run_bare(&mut m, 2e4);
    assert_eq!(m.read_u32(BOOTS), 2);
    assert_eq!(m.cpu.pending_interrupts, 1);
    // A line low stays clear.
    let mut m = machine(SYSRESETREQ);
    run_bare(&mut m, 1e5);
    assert_eq!(m.read_u32(BOOTS), 2);
    assert_eq!(m.cpu.pending_interrupts, 0);
}

#[test]
fn a_line_held_high_is_pending_again_in_a_restarted_core1() {
    let mut b = board(2, SYSRESETREQ);
    b.m.write_u32(TIMER_INTF, 1);
    assert_eq!(run_to(&mut b, 0.3e6), "Deadline");
    assert_eq!(b.m.read_u32(C1_WROTE), 1, "core 1 wrote AIRCR");
    let mut pending = 0;
    b.m.with_core(1, |m| pending = m.cpu.pending_interrupts);
    assert_eq!(pending & 1, 1, "TIMER_IRQ_0 pending again in core 1's NVIC");
}

// ---- part c: the host's reset of a Pico (review R-E) ---------------------
//
// RP2040 Datasheet 2.12.5 p.164 and 2.13.1 p.165 (RUN low resets the whole
// chip through rst_n_run), 4.7.1 p.520 and 4.7.4 p.521 (the watchdog and its
// scratch with it), Table 569 p.523 (REASON: TIMER bit 0, FORCE bit 1);
// SRAM keeps its contents (no reset clears SRAM). The upload: pico-bootrom-
// rp2040 (ef22cd8e) bootrom/virtual_disk.c `_write_uf2_page_complete`
// calls `safe_reboot(0, SRAM_END, 1000)` once every block is written, which
// is `watchdog_reboot` (usb_device_tiny/runtime.c): every PSM block but the
// oscillators, scratch4 0, the counter running out (REASON TIMER). With no
// vector the ROM copies boot2 to SRAM5 (2.8.1.1 p.131).
//
// The image is reset_flash_tests.s (assembly and build commands there).

const FLASH: &[u32] = &[
    0x68384f1a, 0x60383001, 0x40022207, 0x68a94d18, 0x40192303, 0x430a0109, 0x681b4b16, 0x68094916,
    0xd101428b, 0x430a2108, 0x4b1468e9, 0xd1014299, 0x430a2140, 0x491260eb, 0x4b1261e9, 0x405c424c,
    0x4911622c, 0x62ab6269, 0x430a2180, 0x6d214c0f, 0xd3fc0849, 0x480e6da1, 0x23082105, 0x30086001,
    0xd1fb3b01, 0x21ff6122, 0xe7fe6261, 0x20003000, 0x40058000, 0x20041f00, 0x10000000, 0x00001234,
    0xb007c0d3, 0x10000001, 0x20041000, 0xd0000000, 0x40014004,
];

/// GP0-2 boot count, GP3 boot2 in SRAM5, GP4 REASON TIMER, GP5 FORCE, GP6
/// scratch0 kept, GP7 driven (reset_flash_tests.s).
const GP3_BOOT2: u32 = 8;
const GP4_TIMER: u32 = 16;
const GP7_DRIVEN: u32 = 128;

/// A Pico record with the boot ROM and `FLASH`, every header GPIO to
/// ground through 1 Mohm.
#[cfg(feature = "avr")]
fn pico_engine() -> crate::engine::Engine {
    use crate::engine::Engine;
    use crate::kinds;
    use crate::program::{Device, Options, PinRecord, Program};
    let pin = |node: usize| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
    let dev = |kind: u32, ci: usize, pins: &[usize], params: Vec<f64>| Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] };
    let rom = super::r7_tests::bootrom();
    let mut board = dev(kinds::RASPBERRY_PI_PICO, 0, &[1, 0], vec![3.3, 1.0, 0.0, 1e-4]);
    board.pins.extend((0..kinds::PICO_LOGIC_PINS).map(|i| pin(2 + i)));
    board.blob = vec![0.0; 1 + kinds::PICO_LOGIC_PINS];
    board.blob.push(rom.len() as f64);
    board.blob.extend(rom.iter().map(|&w| f64::from(w)));
    board.blob.push(FLASH.len() as f64);
    board.blob.extend(FLASH.iter().map(|&w| f64::from(w)));
    let mut devices = vec![board, dev(kinds::VOLTAGE_SOURCE, 1, &[1, 0], vec![3.3])];
    for i in 0..kinds::PICO_LOGIC_PINS {
        devices.push(dev(kinds::RESISTOR, 2 + i, &[2 + i, 0], vec![1e6]));
    }
    let program = Program { carry: Vec::new(), node_count: 30, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices };
    Engine::load(&program).unwrap()
}

/// GP0-7 as the circuit sees them (board call 16): the bits driven high
/// when all eight drive, None while any does not (released after a reset).
#[cfg(feature = "avr")]
fn driven(e: &mut crate::engine::Engine) -> Option<u32> {
    let codes = e.board_call(0, 16, &[]).unwrap().to_vec();
    let mut bits = 0;
    for (i, &c) in codes.iter().take(8).enumerate() {
        match c as u32 {
            0 => {}
            1 => bits |= 1 << i,
            _ => return None,
        }
    }
    Some(bits)
}

#[cfg(feature = "avr")]
#[test]
fn the_hosts_reset_of_a_pico_is_a_run_pulse() {
    for args in [&[][..], &[1.0][..]] {
        let mut e = pico_engine();
        e.advance(1e-3).unwrap();
        assert_eq!(driven(&mut e), Some(GP7_DRIVEN | 1), "boot 1: no boot2 copy, REASON 0, scratch0 not yet written");
        e.board_call(0, 11, args).expect("a Pico takes the host's reset");
        assert_eq!(driven(&mut e), None, "every pin let go at the call's instant ({args:?})");
        e.advance(2e-3).unwrap();
        // Boot 2 (SRAM kept); RUN cleared scratch (no watchdog-boot vector:
        // the ROM's boot2 path; scratch0 0) and REASON; core 1's ROM ran
        // again (core 0 waits for its 0 before it drives).
        assert_eq!(driven(&mut e), Some(GP7_DRIVEN | GP3_BOOT2 | 2), "{args:?}");
        e.advance(5e-3).unwrap();
        assert_eq!(driven(&mut e), Some(GP7_DRIVEN | GP3_BOOT2 | 2));
    }
}

#[cfg(feature = "avr")]
#[test]
fn the_hosts_upload_to_a_pico_is_the_boot_roms_watchdog_reboot() {
    let mut e = pico_engine();
    e.advance(1e-3).unwrap();
    assert_eq!(driven(&mut e), Some(GP7_DRIVEN | 1));
    e.board_call(0, 11, &[2.0]).expect("a Pico takes the host's upload");
    assert_eq!(driven(&mut e), None);
    // PICO2C-H: in BOOTSEL for the 500 ms the ROM's count takes (part 2
    // below), the program not running.
    e.advance(0.5009).unwrap();
    assert_eq!(driven(&mut e), None, "still in BOOTSEL");
    e.advance(0.502).unwrap();
    // REASON TIMER; scratch4 0 (boot2 path); scratch0 cleared by the RUN
    // pulse into BOOTSEL.
    assert_eq!(driven(&mut e), Some(GP7_DRIVEN | GP4_TIMER | GP3_BOOT2 | 2));
    e.advance(0.505).unwrap();
    assert_eq!(driven(&mut e), Some(GP7_DRIVEN | GP4_TIMER | GP3_BOOT2 | 2));
}

// ---- PICO2C-H part 1: the host's reset lands at its instant ---------------
//
// The board runs ahead of the circuit (up to host::HORIZON); a reset called
// inside that span takes back what the program did past the call: SRAM
// holds what it held at the call's instant (no reset clears SRAM: DS 2.12.5
// p.164 resets the chip's logic, and the program's stores after the call
// never happened). The image is reset_sram_tests.s: each boot copies COUNT
// to SEEN, then stores COUNT + 1 every 605 cycles.

const SRAM_FLASH: &[u32] = &[0x68384f05, 0x68b96078, 0x60b93101, 0x60383001, 0x3a0122c8, 0xe7f9d1fd, 0x20003000];
const COUNT: u32 = VARS;
const SEEN: u32 = VARS + 4;
const SRAM_BOOTS: u32 = VARS + 8;

fn sram_word(b: &PicoBoard, address: u32) -> u32 {
    let o = (address - RAM) as usize;
    u32::from_le_bytes(b.m.sram[o..o + 4].try_into().unwrap())
}

#[test]
fn the_hosts_reset_keeps_sram_as_at_its_instant() {
    use super::host::{PicoHost, HORIZON};
    let board = PicoBoard::from_images(&super::r7_tests::bootrom(), SRAM_FLASH);
    // Reference 1: the same board run straight to the instant, no reset.
    let at = 0.4e-3;
    let mut twin = board.clone();
    while twin.nanos() < at * 1e9 {
        if let BoardStop::Halt(h) = twin.run(at * 1e9) {
            panic!("the twin halted: {h:?}");
        }
    }
    let count_at = sram_word(&twin, COUNT);
    // Reference 2, closed form: the first store of COUNT ends 14 cycles in
    // (ldr 2, ldr 2, str 2, ldr 2, adds 1, str 2, then adds 1, str 2), one
    // more every 5 + 3 * 200 cycles; 8 ns a cycle at 125 MHz.
    let cycles = at * 1e9 / 8.0;
    let closed = ((cycles - 14.0) / 605.0).floor() as u32 + 1;
    assert!(count_at.abs_diff(closed) <= 1, "twin {count_at}, closed form {closed}");
    let mut host = PicoHost::new(board, 0.0);
    // No GPIO interrupt is enabled, so the run-ahead keeps no per-run
    // checkpoint: it stands at HORIZON after this.
    host.service(0.0, true, |_| None, |_| None);
    assert!(host.board.nanos() >= HORIZON * 1e9 - 8.0, "the board ran ahead to {}", host.board.nanos());
    assert!(sram_word(&host.board, COUNT) > count_at + 100, "the run-ahead stored past the instant");
    host.reset(at, false);
    for t in [at, 1e-3, 2e-3, 3e-3] {
        host.service(t, true, |_| None, |_| None);
    }
    assert_eq!(sram_word(&host.board, SRAM_BOOTS), 2, "core 0 booted again");
    assert_eq!(sram_word(&host.board, SEEN), count_at, "the restarted program found COUNT as it was at the reset's instant");
}

/// PICO2C-I: the reset base is refreshed every 64 ms or 62 log entries, not
/// at every run-ahead, so a reset may replay many runs and level changes
/// from an old base. 40 run-aheads with a level change on GP5 every fourth
/// (GP5 is not used by the program) and a reset at 40.3 ms: the restarted
/// program still finds COUNT as at the instant.
#[test]
fn the_hosts_reset_replays_an_old_base_to_its_instant() {
    use super::host::PicoHost;
    let board = PicoBoard::from_images(&super::r7_tests::bootrom(), SRAM_FLASH);
    let at = 40.3e-3;
    let mut twin = board.clone();
    while twin.nanos() < at * 1e9 {
        if let BoardStop::Halt(h) = twin.run(at * 1e9) {
            panic!("the twin halted: {h:?}");
        }
    }
    let count_at = sram_word(&twin, COUNT);
    // Closed form as above: floor((5037500 - 14) / 605) + 1 = 8327.
    let closed = ((at * 1e9 / 8.0 - 14.0) / 605.0).floor() as u32 + 1;
    assert_eq!(closed, 8327);
    assert!(count_at.abs_diff(closed) <= 1, "twin {count_at}, closed form {closed}");
    let mut host = PicoHost::new(board, 0.0);
    for k in 0..=40 {
        let gp5 = (k / 4) % 2 == 1;
        host.service(k as f64 * 1e-3, true, |p| (p == 5).then_some(gp5), |_| None);
    }
    assert!(sram_word(&host.board, COUNT) > count_at + 100, "the run-ahead stored past the instant");
    host.reset(at, false);
    for t in [at, 41e-3, 42e-3, 43e-3] {
        host.service(t, true, |_| None, |_| None);
    }
    assert_eq!(sram_word(&host.board, SRAM_BOOTS), 2, "core 0 booted again");
    assert_eq!(sram_word(&host.board, SEEN), count_at, "the restarted program found COUNT as it was at the reset's instant");
}

// ---- PICO2C-H part 2: the upload's BOOTSEL span in simulated time --------
//
// pico-bootrom-rp2040 (ef22cd8e): `virtual_disk.c:164` calls
// `safe_reboot(0, SRAM_END, 1000)` once the UF2 is written, which is
// `usb_boot_device.c:499-500` `watchdog_reboot`; `runtime.c:88` LOAD =
// 1000 * 1000, `runtime.c:93-98` clk_ref on the 12 MHz crystal and TICK
// 12 cycles: a 1 us tick. The counter goes down twice a tick (DS 4.7.3
// p.520, errata RP2040-E1 p.609), so it reaches zero 500 ms after the
// writes. Until then core 0 runs the ROM's USB boot (`bootrom_main.c:184-
// 212`), never the program, and the ROM drives no user GPIO
// (`_usb_boot(0, 0)`: no activity pin). Then the watchdog resets the chip
// and the program boots as at power-on (the zero-time restart, blocker 75).
// The image is reset_led_tests.s: GP25 driven high, then a spin.

const LED_FLASH: &[u32] = &[0x21054803, 0x48036001, 0x61414903, 0xe7fe6241, 0x400140cc, 0xd0000000, 0x02000000];

/// GP25's drive changes in `b` up to `end` ns: (ns, state).
fn gp25_edges(b: &mut PicoBoard, end: f64) -> Vec<(f64, u32)> {
    let mut out = Vec::new();
    while b.nanos() < end {
        if let BoardStop::Halt(h) = b.run(end) {
            panic!("halted: {h:?}");
        }
        out.extend(b.take_edges().into_iter().filter(|e| e.pin == 25).map(|e| (e.nanos, e.state)));
    }
    out
}

#[test]
fn the_hosts_upload_leaves_the_pico_in_bootsel_until_the_watchdog_runs_out() {
    use super::sio::PIN_HIGH;
    let mut b = PicoBoard::from_images(&super::r7_tests::bootrom(), LED_FLASH);
    // Power-on: FUNCSEL makes GP25 an SIO input, then it is driven high.
    let lit = gp25_edges(&mut b, 1e6);
    assert_eq!(lit.last().map(|e| e.1), Some(PIN_HIGH), "power-on lights GP25: {lit:?}");
    let t0 = b.nanos();
    b.host_reset(true);
    let off: Vec<_> = b.take_edges().into_iter().filter(|e| e.pin == 25).map(|e| (e.nanos, e.state)).collect();
    assert_eq!(off.len(), 1, "the upload lets GP25 go at once: {off:?}");
    // Released to its pad's reset pull-down (PADS_BANK0 0x56, PDE).
    assert_eq!(off, vec![(t0, super::sio::PIN_INPUT_PULLDOWN)]);
    let bootsel = 1000.0 * 1000.0 / 2.0 * 1e3; // LOAD counts, 2 a 1 us tick, in ns
    let dark = gp25_edges(&mut b, t0 + bootsel - 8.0);
    assert!(dark.is_empty(), "the program does not run in BOOTSEL: {dark:?}");
    let again = gp25_edges(&mut b, t0 + bootsel + 1e6);
    // Lit the program's boot time after the counter runs out, as at
    // power-on (GP25 already reads its pull-down, so FUNCSEL makes no edge).
    let boot = lit.last().unwrap().0;
    assert_eq!(again, vec![(t0 + bootsel + boot, PIN_HIGH)], "the program boots as at power-on once the counter runs out");
}
