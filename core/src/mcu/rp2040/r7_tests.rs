//! R7 phase P1: the run-ahead board (`board.rs`) and the delta snapshots
//! (`snap.rs`). Programs are hand-assembled Thumb in SRAM, as `tests.rs`.

use super::board::{PicoBoard, Stop};
use super::snap::{PAGE, SRAM_PAGES};
use super::*;

const RAM: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_1000;
const SIO: u32 = 0xd000_0000;
const IO_BANK0: u32 = 0x4001_4000;
const ADC: u32 = 0x4004_c000;
const LED: u32 = 25;

fn str_imm(rt: u32, rn: u32, imm5: u32) -> u16 {
    (0x6000 | (imm5 << 6) | (rn << 3) | rt) as u16
}
fn ldr_imm(rt: u32, rn: u32, imm5: u32) -> u16 {
    (0x6800 | (imm5 << 6) | (rn << 3) | rt) as u16
}
const NOP: u16 = 0xbf00;
const B_SELF: u16 = 0xe7fe;

/// A machine running `code` from SRAM with r0 = SIO, r1 = the LED's bit,
/// GP25 on SIO (FUNCSEL 5) and output-enabled.
fn led_machine(code: &[u16]) -> Rp2040 {
    let mut m = Rp2040::new();
    m.write_u32(IO_BANK0 + 8 * LED + 4, 5);
    m.write_u32(SIO + 0x024, 1 << LED); // GPIO_OE_SET
    for (i, h) in code.iter().enumerate() {
        m.write_u16(CODE + 2 * i as u32, *h as u32);
    }
    m.cpu.r[15] = CODE;
    m.cpu.set_sp(RAM + 0x4_0000);
    m.cpu.r[0] = SIO;
    m.cpu.r[1] = 1 << LED;
    m.pin_events.clear();
    m
}

fn blink() -> Vec<u16> {
    // set; 4 nops; clr; read GPIO_IN into r2; spin.
    vec![str_imm(1, 0, 5), NOP, NOP, NOP, NOP, str_imm(1, 0, 6), ldr_imm(2, 0, 1), B_SELF]
}

#[test]
fn the_board_stops_at_each_edge_at_the_clock_of_the_write() {
    let mut b = PicoBoard::from_machine(led_machine(&blink()));
    assert_eq!(b.advance(1e6, true), Stop::Edge);
    let e = b.take_edges();
    assert_eq!(e.len(), 1);
    assert_eq!((e[0].pin, e[0].state, e[0].nanos), (LED, sio::PIN_HIGH, 0.0));
    assert_eq!(b.advance(1e6, true), Stop::Edge);
    let e = b.take_edges();
    // STR to SIO is one cycle (cyclesIO 0), NOP one: the clear is 5 cycles on.
    assert_eq!((e[0].pin, e[0].state, e[0].nanos), (LED, sio::PIN_LOW, 5.0 * CYCLE_NANOS));
}

#[test]
fn edges_are_collected_without_stopping_when_asked() {
    let mut b = PicoBoard::from_machine(led_machine(&blink()));
    // The GPIO_IN read still stops the run; the two edges before it do not.
    assert!(matches!(b.advance(1e6, false), Stop::InputRead { .. }));
    assert_eq!(b.take_edges().len(), 2);
}

#[test]
fn an_input_read_stops_before_the_instruction_and_reads_the_level_set_then() {
    let mut b = PicoBoard::from_machine(led_machine(&blink()));
    while b.advance(1e6, true) == Stop::Edge {}
    // Stopped before the LDR: PC on it, r2 untouched, clock at its start.
    assert_eq!(b.m.cpu.r[15], CODE + 12);
    assert_eq!(b.m.cpu.r[2], 0);
    assert_eq!(b.nanos(), 6.0 * CYCLE_NANOS);
    // GP14 as an input (FUNCSEL SIO, IE is on at reset); the host's level
    // at this instant is what the instruction reads.
    b.m.write_u32(IO_BANK0 + 8 * 14 + 4, 5);
    b.set_input(14, true);
    assert_eq!(b.advance(1e6, true), Stop::Deadline);
    assert_eq!(b.m.cpu.r[2] & (1 << 14), 1 << 14);
}

#[test]
fn an_io_bank_status_read_is_an_input_read_too() {
    // r3 = IO_BANK0; LDR r2, [r3, #0] reads GPIO0_STATUS.
    let mut m = led_machine(&[ldr_imm(2, 3, 0), B_SELF]);
    m.cpu.r[3] = IO_BANK0;
    let mut b = PicoBoard::from_machine(m);
    assert_eq!(b.advance(1e6, true), Stop::InputRead { address: IO_BANK0 });
    assert_eq!(b.advance(1e6, true), Stop::Deadline);
}

/// GATE3J (classic rp2040.ts since main's 0dec142b): an output's input
/// buffer sees what the pin drives, so a program reads back its own level
/// (MicroPython's `ext.value(led.value())` after `led.toggle()`).
#[test]
fn an_output_reads_back_the_level_it_drives() {
    // set; read GPIO_IN into r2; spin.
    let mut m = led_machine(&[str_imm(1, 0, 5), ldr_imm(2, 0, 1), B_SELF]);
    // IE on, as pico-sdk's gpio_set_function leaves it (also the reset value, Table 346 p.292).
    m.write_u32(0x4001_c000 + 4 + 4 * LED, 0x56);
    let mut b = PicoBoard::from_machine(m);
    while b.advance(1e6, true) != Stop::Deadline {}
    assert_eq!(b.m.cpu.r[2] & (1 << LED), 1 << LED);
}

/// GATE3J (classic `latchEdgesOnChange`): a pad starts with its level-low
/// status set, and a level given that does not change what the input
/// buffer passes on (IE clear here) latches no edge.
#[test]
fn a_level_the_input_buffer_does_not_pass_on_latches_no_edge() {
    let mut b = PicoBoard::from_machine(led_machine(&[B_SELF]));
    assert_eq!(b.m.sio.gpio[14].irq_status, 1);
    // IE is set at reset (Table 346 p.292): clear it. The IE change re-feeds
    // the (low) level, latching EDGE_LOW as rp2040js's setInputValue does.
    b.m.write_u32(0x4001_c000 + 4 + 4 * 14, 0x16);
    let before = b.m.sio.gpio[14].irq_status;
    b.set_input(14, true);
    assert_eq!(b.m.sio.gpio[14].irq_status, before);
}

#[test]
fn the_adc_sample_stops_the_clock_at_the_sample_instant() {
    // r3 = ADC, r4 = CS: EN | START_ONE | AINSEL 2; STR starts the read,
    // whose sample alarm is 2 us on (rp2040js's sampleTime).
    let mut m = led_machine(&[str_imm(4, 3, 0), B_SELF]);
    m.cpu.r[3] = ADC;
    m.cpu.r[4] = 1 | (1 << 2) | (2 << 12);
    let mut b = PicoBoard::from_machine(m);
    b.set_adc(2, 1234.0);
    assert_eq!(b.advance(1e6, true), Stop::AdcSample { channel: 2 });
    assert_eq!(b.nanos(), 2000.0);
    // Set at the sample instant, after the store: this is the value read.
    b.set_adc(2, 3000.0);
    assert_eq!(b.advance(1e6, true), Stop::Deadline);
    assert_eq!(b.m.read_u32(ADC + 0x04), 3000);
}

#[test]
fn a_sleeping_core_idles_to_the_deadline() {
    // WFI with nothing scheduled: classic idles its budget out.
    let mut b = PicoBoard::from_machine(led_machine(&[0xbf30, B_SELF]));
    assert_eq!(b.advance(1e6, true), Stop::Deadline);
    assert_eq!(b.nanos(), 1e6);
    assert!(b.m.cpu.waiting);
}

#[test]
fn a_snapshot_copies_only_the_sram_pages_stored_to_since_the_last() {
    // Stores to two pages far apart, then spins.
    let mut m = led_machine(&[str_imm(1, 5, 0), str_imm(1, 6, 0), B_SELF]);
    m.cpu.r[5] = RAM + 0x8000;
    m.cpu.r[6] = RAM + 0x3_0000;
    let mut b = PicoBoard::from_machine(m);
    let s0 = b.snapshot();
    assert_eq!(s0.machine.copied_pages, SRAM_PAGES);
    b.advance(1e3, true);
    let s1 = b.snapshot();
    assert_eq!(s1.machine.copied_pages, 2);
    assert_eq!(s1.machine.sram_byte(0x8003), (1u32 << LED >> 24) as u8);
    assert_eq!(s0.machine.sram_byte(0x8003), 0);
    let s2 = b.snapshot();
    assert_eq!(s2.machine.copied_pages, 0);
}

#[test]
fn restore_puts_back_the_machine_and_reruns_identically() {
    let mut b = PicoBoard::from_machine(led_machine(&blink()));
    let s = b.snapshot();
    let mut first = Vec::new();
    while b.advance(1e4, true) != Stop::Deadline {
        first.extend(b.take_edges());
    }
    let (pc, ns) = (b.m.cpu.r[15], b.nanos());
    b.m.write_u32(RAM + 5 * PAGE as u32, 0xdead_beef);
    b.restore(&s);
    assert_eq!(b.nanos(), 0.0);
    assert_eq!(b.m.read_u32(RAM + 5 * PAGE as u32), 0);
    let mut again = Vec::new();
    while b.advance(1e4, true) != Stop::Deadline {
        again.extend(b.take_edges());
    }
    assert_eq!(again, first);
    assert_eq!((b.m.cpu.r[15], b.nanos()), (pc, ns));
}

#[test]
fn flash_is_shared_until_written_and_a_snapshot_keeps_only_written_pages() {
    let mut m = Rp2040::new();
    std::rc::Rc::make_mut(&mut m.flash)[0x100] = 0x42;
    let mut b = PicoBoard::from_machine(m);
    let mut c = b.clone();
    assert!(b.shares_flash_table(&c));
    assert!(std::rc::Rc::ptr_eq(&b.m.flash, &c.m.flash));
    let s = b.snapshot();
    // A bus write to flash (the reference allows it) copies the live image
    // once; the clone and the snapshot keep the table.
    b.m.write_u32(0x1000_2000, 0x1122_3344);
    assert!(!std::rc::Rc::ptr_eq(&b.m.flash, &c.m.flash));
    assert_eq!(c.m.read_u32(0x1000_2000), 0xffff_ffff);
    let s2 = b.snapshot();
    b.restore(&s);
    assert_eq!(b.m.read_u32(0x1000_2000), 0xffff_ffff);
    assert_eq!(b.m.read_u32(0x1000_0100) & 0xff, 0x42);
    b.restore(&s2);
    assert_eq!(b.m.read_u32(0x1000_2000), 0x1122_3344);
    assert_eq!(b.m.flash_written.iter().copied().collect::<Vec<_>>(), vec![2]);
}

#[test]
fn the_new_stops_have_their_own_abi_codes() {
    // The lock-step harness reads stop codes 1-6; the board's traps are
    // never armed there, but a code must not alias an existing one.
    assert!(!Stop::Deadline.eq(&Stop::Edge));
    assert!(!super::Stop::InputRead { address: 0 }.step_completed());
    assert!(super::Stop::AdcSample.step_completed());
}

// ---- MicroPython on the board ----------------------------------------------

pub(super) fn repo_file(rel: &str) -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join(rel)
}

/// The B1 boot ROM words from brownout's `rp2040-bootrom.ts`, read as the
/// lock-step script does (every 0x-prefixed 8-digit word after the array).
pub(super) fn bootrom() -> Vec<u32> {
    let text = std::fs::read_to_string(repo_file("src/sim/engine/rp2040-bootrom.ts")).unwrap();
    let body = &text[text.find("new Uint32Array([").unwrap()..];
    let b = body.as_bytes();
    let mut words = Vec::new();
    let mut i = 0;
    while i + 10 <= b.len() {
        if b[i] == b'0' && b[i + 1] == b'x' && b[i + 2..i + 10].iter().all(|c| c.is_ascii_hexdigit()) {
            words.push(u32::from_str_radix(&body[i + 2..i + 10], 16).unwrap());
            i += 10;
        } else {
            i += 1;
        }
    }
    words
}

#[test]
fn micropython_reaches_its_repl_banner_on_the_board() {
    let uf2 = std::fs::read(repo_file("test/fixtures/firmware/pico-micropython.uf2")).unwrap();
    let rom = bootrom();
    assert_eq!(rom.len(), BOOTROM_WORDS);
    let mut b = PicoBoard::new(&rom, &uf2);
    let banner = b"MicroPython v1.28.0";
    let found = |b: &PicoBoard| b.serial_out().windows(banner.len()).any(|w| w == banner);
    let mut nudged = false;
    let (mut reads, mut edges) = (0u32, 0u32);
    // The wrapper's REPL nudge (CR LF) at 200 ms; the banner by 400 ms.
    while b.nanos() < 400e6 && !found(&b) {
        let end = if nudged { 400e6 } else { 200e6 };
        match b.advance(end, true) {
            Stop::Deadline if !nudged => {
                b.m.cdc_send(b"\r\n");
                nudged = true;
            }
            Stop::Deadline => {}
            Stop::Edge => edges += b.take_edges().len() as u32,
            Stop::InputRead { .. } => reads += 1,
            Stop::AdcSample { .. } => {}
            Stop::Halt(h) => panic!("halted {h:?} at {} ns", b.nanos()),
        }
    }
    let text = String::from_utf8_lossy(b.serial_out()).into_owned();
    assert!(found(&b), "no banner by {} ns; serial {:?}", b.nanos(), text);
    eprintln!("banner at {:.3} ms, {} steps, {reads} input reads, {edges} edges; serial {:?}", b.nanos() / 1e6, b.m.steps, text);
}

// ---- The board host in simulated time --------------------------------------

use super::host::PicoHost;

fn blink_host() -> PicoHost {
    let mut b = PicoBoard::from_machine(led_machine(&blink()));
    b.m.write_u32(IO_BANK0 + 8 * 14 + 4, 5);
    b.m.write_u32(0x4001_c000 + 4 + 4 * 14, 0x56);
    PicoHost::new(b, 1.0)
}

#[test]
fn the_host_shows_an_edge_only_when_its_time_comes() {
    let mut h = blink_host();
    let low = |_: usize| Some(false);
    // The set lands at the start; the clear 5 cycles (40 ns) on.
    assert!(h.service(1.0, true, low, |_| None));
    assert_eq!(h.shown(LED as usize), sio::PIN_HIGH);
    let t = h.next_time().unwrap();
    assert!((t - (1.0 + 40e-9)).abs() < 1e-15, "{t}");
    assert!(!h.service(1.0 + 20e-9, true, low, |_| None));
    assert_eq!(h.shown(LED as usize), sio::PIN_HIGH);
    assert!(h.service(t, true, low, |_| None));
    assert_eq!(h.shown(LED as usize), sio::PIN_LOW);
}

#[test]
fn the_host_serves_a_read_with_the_level_at_its_instant() {
    let mut h = blink_host();
    h.service(1.0, true, |_| Some(false), |_| None);
    let t_clear = h.next_time().unwrap();
    h.service(t_clear, true, |_| Some(false), |_| None);
    // The read is due one cycle after the clear (48 ns).
    let t_read = h.next_time().unwrap();
    assert!((t_read - (1.0 + 48e-9)).abs() < 1e-15, "{t_read}");
    assert_eq!(h.board.m.cpu.r[2], 0);
    h.service(t_read, true, |pin| Some(pin == 14), |_| None);
    assert_eq!(h.board.m.cpu.r[2] & (1 << 14), 1 << 14);
    // Then it spins: the next stop is the horizon, on the first
    // instruction boundary at or past it.
    let d = h.next_time().unwrap() - (t_read + super::host::HORIZON);
    assert!((-1e-15..100e-9).contains(&d), "{d}");
}

#[test]
fn an_unpowered_host_does_not_run_and_resumes_at_power_up() {
    let mut h = blink_host();
    assert!(!h.service(1.0, false, |_| Some(false), |_| None));
    assert_eq!(h.next_time(), None);
    assert_eq!(h.board.nanos(), 0.0);
    assert!(h.service(2.0, true, |_| Some(false), |_| None));
    let t = h.next_time().unwrap();
    assert!((t - (2.0 + 40e-9)).abs() < 1e-12, "{t}");
}

// W7-R7b P2: the two P1 limits.

#[test]
fn a_dma_read_of_gpio_in_is_not_an_input_read() {
    // The core spins; channel 0 copies GPIO_IN to RAM once, permanently paced.
    let mut b = PicoBoard::from_machine(led_machine(&[B_SELF]));
    b.m.write_u32(IO_BANK0 + 8 * 14 + 4, 5);
    b.m.write_u32(0x4001_c000 + 4 + 4 * 14, 0x56);
    b.set_input(14, true);
    const DMA: u32 = 0x5000_0000;
    b.m.write_u32(DMA, SIO + 4); // READ_ADDR
    b.m.write_u32(DMA + 4, RAM); // WRITE_ADDR
    b.m.write_u32(DMA + 8, 1); // TRANS_COUNT
    // CTRL_TRIG: EN, DATA_SIZE word, CHAIN_TO itself (no chain), TREQ permanent.
    b.m.write_u32(DMA + 0xc, 1 | (2 << 2) | (0 << 11) | (0x3f << 15));
    // Only an instruction's read is the host's turn; the DMA reads the level
    // the circuit last set.
    assert_eq!(b.advance(1e4, true), Stop::Deadline);
    assert_eq!(b.m.read_u32(RAM) & (1 << 14), 1 << 14);
}

#[test]
fn an_ldm_over_gpio_in_stops_before_any_of_its_accesses() {
    // LDMIA r0!, {r2, r3, r4} from SIO + 4: GPIO_IN, GPIO_HI_IN, then the
    // unmapped 0x00c (a counted warning, the reference's log line). The
    // re-run after the host's turn must make each access exactly once.
    let ldm = (0xc800 | (0 << 8) | 0b11100) as u16;
    let mut m = led_machine(&[ldm, B_SELF]);
    m.cpu.r[0] = SIO + 4;
    let mut b = PicoBoard::from_machine(m);
    let w0 = b.m.warnings;
    assert_eq!(b.advance(1e6, true), Stop::InputRead { address: SIO + 4 });
    assert_eq!(b.m.warnings, w0, "the trapped LDM made no access");
    assert_eq!(b.m.cpu.r[0], SIO + 4);
    assert_eq!(b.advance(1e6, true), Stop::Deadline);
    assert_eq!(b.m.warnings, w0 + 1, "each access once");
    assert_eq!(b.m.cpu.r[0], SIO + 16);
}

#[test]
fn a_pop_over_gpio_in_stops_before_any_access() {
    // POP {r2, r3, r4} with SP on SIO + 4: GPIO_IN, GPIO_HI_IN, the unmapped
    // 0x00c. The trap comes before the first access; the re-run makes each once.
    let pop = (0xbc00 | 0b11100) as u16;
    let mut m = led_machine(&[pop, B_SELF]);
    m.cpu.set_sp(SIO + 4);
    let mut b = PicoBoard::from_machine(m);
    let w0 = b.m.warnings;
    assert_eq!(b.advance(1e6, true), Stop::InputRead { address: SIO + 4 });
    assert_eq!((b.m.warnings, b.m.cpu.sp()), (w0, SIO + 4));
    assert_eq!(b.advance(1e6, true), Stop::Deadline);
    assert_eq!((b.m.warnings, b.m.cpu.sp()), (w0 + 1, SIO + 16));
}

/// A host whose GP14 raises IO_IRQ_BANK0 on a rising edge; the handler sets
/// the LED and spins; the main program spins.
fn irq_host() -> PicoHost {
    const TABLE: u32 = RAM + 0x8000;
    const HANDLER: u32 = CODE + 0x100;
    let mut m = led_machine(&[B_SELF]);
    m.write_u16(HANDLER, str_imm(1, 0, 5) as u32); // GPIO_OUT_SET
    m.write_u16(HANDLER + 2, B_SELF as u32);
    m.write_u32(TABLE + 4 * (16 + 13), HANDLER | 1);
    m.write_u32(0xe000_ed08, TABLE); // VTOR
    m.write_u32(0xe000_e100, 1 << 13); // NVIC_ISER: IO_IRQ_BANK0
    m.write_u32(IO_BANK0 + 8 * 14 + 4, 5);
    m.write_u32(0x4001_c000 + 4 + 4 * 14, 0x56);
    m.write_u32(IO_BANK0 + 0x104, 0x8 << 24); // PROC0_INTE1: GPIO14 EDGE_HIGH
    PicoHost::new(PicoBoard::from_machine(m), 1.0)
}

#[test]
fn an_interrupt_input_is_given_at_the_instant_it_changes() {
    let mut h = irq_host();
    assert_eq!(h.board.interrupt_inputs(), 1 << 14);
    h.service(1.0, true, |_| Some(false), |_| None);
    // The board has run ahead to its horizon; GP14 rises 100 us in.
    let t = 1.0 + 100e-6;
    // The input is given at its instant, not at the horizon the board had
    // run to. PICOEXC (blocker 70): the entry takes 15 cycles (Cortex-M0+
    // TRM DDI 0484C 3.6.1 p.3-10) before the handler's first instruction
    // sets the LED, so its edge is 15 x 8 ns after the input (rp2040js:
    // at the input's instant).
    assert!(!h.service(t, true, |pin| Some(pin == 14), |_| None), "not yet at the input's instant");
    let at = h.next_time().expect("the LED's edge is queued");
    assert!((at - t - 15.0 * 8e-9).abs() < 1e-12, "the edge {} ns after the input", (at - t) * 1e9);
    assert!(h.service(at, true, |pin| Some(pin == 14), |_| None), "the LED is shown on");
    assert_eq!(h.shown(LED as usize), sio::PIN_HIGH);
}


#[test]
fn a_board_from_record_images_starts_at_the_xip_base_with_adc4_seeded() {
    let b = PicoBoard::from_images(&[0x2004_2000, 0xef], &[0xe7fe_e7fe, 0x1234_5678]);
    assert_eq!(b.m.cpu.r[15], 0x1000_0000);
    assert_eq!(b.m.bootrom[1], 0xef);
    assert_eq!(b.m.flash[4..8], 0x1234_5678u32.to_le_bytes());
    assert_eq!(b.m.periph.adc.channel_values[4], 876.0);
    // No reset clears it (classic re-seeds on its wrapper's reset).
    let mut b = b;
    b.m.reset();
    assert_eq!(b.m.periph.adc.channel_values[4], 876.0);
}

#[test]
fn a_read_gives_no_level_to_a_driving_gpio() {
    let mut h = blink_host();
    let high = |_: usize| Some(true);
    let mut t = 1.0;
    // Serve to the GPIO_IN read (the LED is driven LOW by then).
    for _ in 0..4 {
        h.service(t, true, high, |_| None);
        t = h.next_time().unwrap();
    }
    assert!(h.board.m.sio.gpio[14].raw_input_value);
    assert!(!h.board.m.sio.gpio[LED as usize].raw_input_value, "classic skips a driving pin");
}
