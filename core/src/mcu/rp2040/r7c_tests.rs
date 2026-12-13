//! W7-R7c: the PIO in simulated time (coordinator ruling (B), 2026-12-13).
//!
//! Every figure is from the RP2040 Datasheet (RP-008371-DS-2, release 13,
//! build 19/11/2026, build version 4c5ccacb2c2f): section 3.5.5 Clock
//! Dividers (p. 327-328), Table 377 CTRL (p. 356), Table 390 SMx_CLKDIV
//! (p. 361), section 3.4.3.2 (WAIT; delay cycles begin after a stall, p. 314)
//! and the WS2812 program of section 3.6.2 (p. 335-336: T1 = 3, T2 = 3,
//! T3 = 4, `div = clk_sys / (freq * cycles_per_bit)`).

use super::board::PicoBoard;
use super::host::PicoHost;
use super::*;

const PIO0: u32 = 0x5020_0000;
const CTRL: u32 = PIO0;
const TXF0: u32 = PIO0 + 0x010;
const INSTR_MEM0: u32 = PIO0 + 0x048;
const SM_BASE: [u32; 4] = [PIO0 + 0x0c8, PIO0 + 0x0e0, PIO0 + 0x0f8, PIO0 + 0x110];
const CLKDIV: u32 = 0x00;
const EXECCTRL: u32 = 0x04;
const SHIFTCTRL: u32 = 0x08;
const INSTR: u32 = 0x10;
const PINCTRL: u32 = 0x14;
const IO_BANK0: u32 = 0x4001_4000;
const PADS_BANK0: u32 = 0x4001_c000;
const SYS_NS: f64 = 8.0;

/// The datasheet's ws2812.pio (section 3.6.2), assembled at offset 0:
/// `out x, 1 side 0 [3]`, `jmp !x 3 side 1 [2]`, `jmp 0 side 1 [2]`,
/// `nop side 0 [2]` (`.side_set 1`, so 4 delay bits).
const WS2812: [u32; 4] = [0x6321, 0x1223, 0x1200, 0xa242];
const T1: u32 = 3;
const T2: u32 = 3;
const T3: u32 = 4;

/// A machine in simulated-time PIO mode, core idle (no instruction runs:
/// the tests tick the clock themselves).
fn machine() -> Rp2040 {
    let mut m = Rp2040::new();
    m.host_turn_steps = 0;
    m.pio_sim_time = true;
    m
}

/// Loads `program` and sets state machine `sm` up on GPIO `pin` (FUNCSEL 6,
/// output via `set pindirs, 1`), with `clkdiv` (INT << 16 | FRAC << 8),
/// side-set count `sideset` at `pin`, SET at `pin` count 1, wrap
/// `bottom..=top`, and `shiftctrl`. Restarts its divider; does not enable.
fn setup(m: &mut Rp2040, sm: usize, program: &[u32], pin: u32, clkdiv: u32, sideset: u32, wrap: (u32, u32), shiftctrl: u32) {
    for (i, op) in program.iter().enumerate() {
        m.write_u32(INSTR_MEM0 + 4 * i as u32, *op);
    }
    m.write_u32(IO_BANK0 + 8 * pin + 4, 6);
    let b = SM_BASE[sm];
    m.write_u32(b + CLKDIV, clkdiv);
    m.write_u32(b + EXECCTRL, wrap.1 << 12 | wrap.0 << 7);
    m.write_u32(b + SHIFTCTRL, shiftctrl);
    m.write_u32(b + PINCTRL, sideset << 29 | 1 << 26 | pin << 10 | pin << 5);
    m.write_u32(b + INSTR, 0xe081); // set pindirs, 1
    m.write_u32(b + INSTR, wrap.0); // jmp <bottom>
    m.write_u32(CTRL, 1 << (8 + sm) | 1 << (4 + sm)); // CLKDIV_RESTART, SM_RESTART
}

/// (rise, fall) instants of every high pulse on `pin`, from the pin events.
fn pulses(m: &Rp2040, pin: u32) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let mut rise = None;
    for e in m.pin_events.iter().filter(|e| e.pin == pin) {
        match e.state {
            sio::PIN_HIGH => rise = Some(e.nanos),
            sio::PIN_LOW => {
                if let Some(r) = rise.take() {
                    out.push((r, e.nanos));
                }
            }
            _ => {}
        }
    }
    out
}

/// The datasheet's `ws2812_program_init` at 800 kHz on a 125 MHz clk_sys:
/// div = 125e6 / (800e3 * 10) = 15.625, INT 15, FRAC 0.625 * 256 = 160;
/// autopull at 24 bits, shifting left. Three pixels (72 bits) queued.
fn ws2812(clkdiv: u32) -> (Rp2040, Vec<u32>) {
    let mut m = machine();
    let shift = 1 << 17 | 1 << 18 | 24 << 25; // AUTOPULL, IN_SHIFTDIR right, PULL_THRESH 24, OUT left
    setup(&mut m, 0, &WS2812, 2, clkdiv, 1, (0, 3), shift);
    let pixels = [0x00a5_f00f, 0x0081_7e3c, 0x00ff_0001];
    for p in pixels {
        m.write_u32(TXF0, p << 8);
    }
    m.pin_events.clear();
    m.write_u32(CTRL, 1);
    m.clock_tick(200_000.0);
    let bits = pixels.iter().flat_map(|p| (0..24).rev().map(move |i| (p >> i) & 1)).collect();
    (m, bits)
}

#[test]
fn ws2812_bit_timings_follow_the_clock_divider() {
    let (m, bits) = ws2812(15 << 16 | 160 << 8);
    let p = pulses(&m, 2);
    assert_eq!(p.len(), 72, "one high pulse per bit");
    // Datasheet 3.6.2: a 0 is high T1 cycles, a 1 high T1 + T2; a bit is
    // T1 + T2 + T3 = 10 cycles. One cycle = 15.625 sys clocks (3.5.5:
    // periods of n or n + 1, steady rate n + f/256): T0H 375 ns, T1H 750 ns,
    // bit 1250 ns, each within one sys clock of jitter.
    let cyc = 15.625 * SYS_NS;
    let (t0h, t1h, per) = (T1 as f64 * cyc, (T1 + T2) as f64 * cyc, (T1 + T2 + T3) as f64 * cyc);
    assert_eq!((t0h, t1h, per), (375.0, 750.0, 1250.0));
    let mut seen = [(f64::MAX, f64::MIN); 3];
    for (i, (&(r, f), &bit)) in p.iter().zip(&bits).enumerate() {
        let high = f - r;
        let want = if bit == 1 { t1h } else { t0h };
        assert!((high - want).abs() <= SYS_NS, "bit {i} ({bit}): high {high} ns, want {want} +- 8");
        let k = bit as usize;
        seen[k] = (seen[k].0.min(high), seen[k].1.max(high));
        if let Some(&(r2, _)) = p.get(i + 1) {
            let period = r2 - r;
            assert!((period - per).abs() <= SYS_NS, "bit {i}: period {period} ns");
            seen[2] = (seen[2].0.min(period), seen[2].1.max(period));
        }
    }
    // The fraction averages out exactly: 8 bits = 80 cycles = 1250 sys clocks.
    for i in 0..(p.len() - 8) {
        assert_eq!(p[i + 8].0 - p[i].0, 8.0 * per, "8 bits from bit {i}");
    }
    let mean = (p[71].0 - p[0].0) / 71.0;
    eprintln!(
        "WS2812 @ div 15.625: T0H {:?} ns, T1H {:?} ns, period {:?} ns, mean period {mean:.3} ns",
        seen[0], seen[1], seen[2]
    );
}

#[test]
fn ws2812_at_divisor_one_runs_every_system_clock() {
    let (m, bits) = ws2812(1 << 16);
    let p = pulses(&m, 2);
    assert_eq!(p.len(), 72);
    for (i, (&(r, f), &bit)) in p.iter().zip(&bits).enumerate() {
        let want = if bit == 1 { T1 + T2 } else { T1 } as f64 * SYS_NS;
        assert_eq!(f - r, want, "bit {i}");
        if let Some(&(r2, _)) = p.get(i + 1) {
            assert_eq!(r2 - r, 10.0 * SYS_NS, "bit {i}");
        }
    }
}

/// `set pins, 1` / `set pins, 0`, wrapping: a square wave of one machine
/// cycle per level.
const SQUARE: [u32; 2] = [0xe001, 0xe000];

#[test]
fn a_fractional_divisor_alternates_n_and_n_plus_one_periods() {
    // 2.5 (datasheet Figure 47): periods of 2 and 3 sys clocks.
    let mut m = machine();
    setup(&mut m, 0, &SQUARE, 4, 2 << 16 | 128 << 8, 0, (0, 1), 0);
    m.pin_events.clear();
    m.write_u32(CTRL, 1);
    m.clock_tick(400.0);
    let t: Vec<f64> = m.pin_events.iter().filter(|e| e.pin == 4).map(|e| e.nanos).collect();
    assert!(t.len() >= 19, "{} edges", t.len());
    let gaps: Vec<f64> = t.windows(2).map(|w| (w[1] - w[0]) / SYS_NS).collect();
    assert!(gaps.iter().all(|&g| g == 2.0 || g == 3.0), "{gaps:?}");
    assert_eq!(t[t.len() - 1] - t[t.len() - 3], 5.0 * SYS_NS, "two periods are 5 sys clocks");
}

#[test]
fn an_integer_divisor_of_zero_is_65536() {
    // Table 390: "Value of 0 is interpreted as 65536".
    let mut m = machine();
    setup(&mut m, 0, &SQUARE, 4, 0, 0, (0, 1), 0);
    m.pin_events.clear();
    m.write_u32(CTRL, 1);
    m.clock_tick(4.0 * 65536.0 * SYS_NS);
    let t: Vec<f64> = m.pin_events.iter().filter(|e| e.pin == 4).map(|e| e.nanos).collect();
    assert_eq!(t.len(), 4);
    assert!(t.windows(2).all(|w| w[1] - w[0] == 65536.0 * SYS_NS), "{t:?}");
}

#[test]
fn only_enabled_machines_run() {
    // Table 377 SM_ENABLE: "When disabled, a state machine will cease
    // executing instructions, except those written directly to SMx_INSTR".
    let mut m = machine();
    setup(&mut m, 0, &SQUARE, 4, 1 << 16, 0, (0, 1), 0);
    setup(&mut m, 1, &SQUARE, 5, 1 << 16, 0, (0, 1), 0);
    m.pin_events.clear();
    m.write_u32(CTRL, 0b01);
    m.clock_tick(800.0);
    assert!(m.pin_events.iter().any(|e| e.pin == 4));
    assert!(!m.pin_events.iter().any(|e| e.pin == 5), "SM1 is disabled");
    // Disabled again: SM0 stops where it stood.
    m.write_u32(CTRL, 0);
    m.pin_events.clear();
    m.clock_tick(800.0);
    assert!(m.pin_events.is_empty());
}

#[test]
fn delay_cycles_follow_a_stall_and_the_stalled_out_completes_on_a_machine_clock() {
    // ws2812 at divisor 4, FIFO empty: the first `out` stalls (side-set 0).
    // A word written later is taken at the machine's next clock, then the
    // [T3 - 1] delay, then the `jmp` raises the line: the rise is on the
    // machine's clock grid, 4 cycles (16 sys clocks) after the take.
    let mut m = machine();
    setup(&mut m, 0, &WS2812, 2, 4 << 16, 1, (0, 3), 1 << 17 | 1 << 18 | 24 << 25);
    m.write_u32(CTRL, 1);
    m.clock_tick(1000.0);
    m.pin_events.clear();
    m.write_u32(TXF0, 0x8000_0000);
    m.clock_tick(1000.0);
    let rise = m.pin_events.iter().find(|e| e.pin == 2 && e.state == sio::PIN_HIGH).expect("a pulse").nanos;
    // The write lands at 1000 ns = sys clock 125; the restart was at clock 0
    // (before the 1000 ns tick), so machine clocks are at multiples of 4:
    // take at 128, delay 3 clocks to 140, the jmp executes at 144.
    assert_eq!(rise, 144.0 * SYS_NS);
}

#[test]
fn reference_mode_keeps_the_host_turn() {
    // Without the switch the block still runs its first 1000 steps inside
    // the CTRL write, as rp2040js does (the lock-step's reference mode).
    let mut m = Rp2040::new();
    setup(&mut m, 0, &SQUARE, 4, 0, 0, (0, 1), 0);
    m.pin_events.clear();
    m.write_u32(CTRL, 1);
    assert!(m.pin_events.iter().filter(|e| e.pin == 4).count() > 100);
}

/// `wait 1 gpio 14`, `set pins, 1`, `jmp 2` on GP15; the core spins.
fn pio_wait_host() -> PicoHost {
    let mut m = machine();
    let code = 0x2000_0000;
    m.write_u16(code, 0xe7fe); // b .
    m.cpu.r[15] = code;
    m.cpu.set_sp(0x2004_0000);
    m.write_u32(IO_BANK0 + 8 * 14 + 4, 5);
    m.write_u32(PADS_BANK0 + 4 + 4 * 14, 0x56);
    setup(&mut m, 0, &[0x208e, 0xe001, 0x0002], 15, 1 << 16, 0, (0, 31), 0);
    m.write_u32(CTRL, 1);
    let b = PicoBoard::from_machine(m);
    assert!(b.m.pio_sim_time, "a board runs its PIO in simulated time");
    PicoHost::new(b, 1.0)
}

#[test]
fn a_pin_a_running_machine_reads_is_a_sync_point() {
    let mut h = pio_wait_host();
    assert_ne!(h.interrupt_inputs() & 1 << 14, 0, "WAIT GPIO 14 makes GP14 an input the host gives at once");
    h.service(1.0, true, |_| Some(false), |_| None);
    let t = 1.0 + 100e-6;
    h.service(t, true, |pin| Some(pin == 14), |_| None);
    // The machine sees GP14 at its next clock, then `set pins` drives GP15
    // a clock later: a few ns after the input, not at the board's horizon.
    let next = h.next_time().expect("the edge is queued");
    assert!(next > t && next - t < 50e-9, "GP15 rises {:.1} ns after GP14", (next - t) * 1e9);
    assert!(h.service(next, true, |pin| Some(pin == 14), |_| None));
    assert_eq!(h.shown(15), sio::PIN_HIGH);
}

#[test]
fn a_sleeping_core_wakes_at_the_pio_interrupt_inside_a_long_tick() {
    // `set x, 31 [31]`, `jmp x-- 1 [31]`, `irq 0`, `jmp 3` at divisor 1: the
    // flag rises on the machine's 1057th clock (32 + 32 * 32 cycles, then the
    // irq). A core asleep with PIO0_IRQ_0 enabled wakes there, and the tick
    // the sleep made stops at that instant.
    let mut m = machine();
    m.write_u32(0xe000_e100, 1 << 7); // NVIC_ISER: PIO0_IRQ_0
    m.write_u32(PIO0 + 0x12c, 1 << 8); // IRQ0_INTE: SM0's flag
    setup(&mut m, 0, &[0xff3f, 0x1f41, 0xc000, 0x0003], 6, 1 << 16, 0, (0, 31), 0);
    m.write_u32(CTRL, 1);
    m.cpu.waiting = true;
    m.clock_tick(1e6);
    assert!(!m.cpu.waiting, "the core woke");
    assert_eq!(m.periph.pio[0].irq & 1, 1);
    assert_eq!(m.clock.nanos, 1057.0 * SYS_NS, "the sleep ends at the flag");
}

// ---- Cost on a typical Pico board (release, `--ignored`) --------------------

/// MicroPython 1.28.0 booted to its REPL on a board, then `script` pasted
/// (raw paste mode, Ctrl-E .. Ctrl-D). `reference` puts the PIO back on the
/// host turn every 1000 steps (the board before W7-R7c).
fn mpy_board(script: &str, reference: bool) -> PicoBoard {
    use super::board::Stop;
    let uf2 = std::fs::read(super::r7_tests::repo_file("test/fixtures/firmware/pico-micropython.uf2")).unwrap();
    let mut b = PicoBoard::new(&super::r7_tests::bootrom(), &uf2);
    if reference {
        b.m.set_pio_sim_time(false);
        b.m.host_turn_steps = super::board::PIO_HOST_TURN_STEPS;
    }
    let run = |b: &mut PicoBoard, end: f64| loop {
        match b.advance(end, false) {
            Stop::Deadline => break,
            Stop::Halt(h) => panic!("halted {h:?} at {} ns", b.nanos()),
            _ => {}
        }
    };
    run(&mut b, 200e6);
    b.m.cdc_send(b"\r\n");
    run(&mut b, 400e6);
    let mut paste = vec![0x05u8];
    paste.extend(script.replace('\n', "\r\n").bytes());
    paste.push(0x04);
    b.m.cdc_send(&paste);
    run(&mut b, 600e6);
    b.take_edges();
    b
}

/// Wall time per simulated ms over `ms`, and the edges on `pin`.
fn measure(b: &mut PicoBoard, ms: f64, pin: u32) -> (f64, Vec<(f64, u32)>) {
    let start = std::time::Instant::now();
    let end = b.nanos() + ms * 1e6;
    let mut edges = Vec::new();
    while b.nanos() < end {
        if let super::board::Stop::Halt(h) = b.advance(end, false) {
            panic!("halted {h:?}");
        }
        edges.extend(b.take_edges().into_iter().filter(|e| e.pin == pin).map(|e| (e.nanos, e.state)));
    }
    (start.elapsed().as_secs_f64() * 1e3 / ms, edges)
}

const MPY_BLINK: &str = "import machine,time\np=machine.Pin(25,machine.Pin.OUT)\nwhile 1:\n p.toggle()\n time.sleep_ms(1)\n";

/// The datasheet's ws2812 program (3.6.2) through MicroPython's PIO
/// assembler at 8 MHz (MicroPython computes the divider, 15.625), eight
/// pixels per ms.
const MPY_WS2812: &str = "import rp2,machine,time
@rp2.asm_pio(sideset_init=rp2.PIO.OUT_LOW,out_shiftdir=rp2.PIO.SHIFT_LEFT,autopull=True,pull_thresh=24)
def ws():
 wrap_target()
 label('b')
 out(x,1).side(0)[3]
 jmp(not_x,'d').side(1)[2]
 jmp('b').side(1)[2]
 label('d')
 nop().side(0)[2]
 wrap()
sm=rp2.StateMachine(0,ws,freq=8000000,sideset_base=machine.Pin(2))
sm.active(1)
while 1:
 for i in range(8):sm.put(0xa5f00f<<8)
 time.sleep_ms(1)
";

#[test]
#[ignore]
fn pio_cost_on_a_micropython_board() {
    for (name, script, pin) in [("blink", MPY_BLINK, 25), ("ws2812", MPY_WS2812, 2)] {
        for reference in [true, false] {
            let mut b = mpy_board(script, reference);
            {
                use crate::snapshot::HeapBytes;
                let mut w = crate::snapshot::Walk::default();
                let live = b.heap_bytes(&mut w);
                let copy = b.clone();
                eprintln!("{name}: board {live} heap bytes live, a clone allocates {}", copy.heap_bytes(&mut w));
            }
            let (_, _) = measure(&mut b, 5.0, pin);
            let mut wall = f64::MAX;
            let mut edges = Vec::new();
            for _ in 0..5 {
                let (w, e) = measure(&mut b, 100.0, pin);
                wall = wall.min(w);
                edges = e;
            }
            let mut highs: Vec<f64> = edges.windows(2).filter(|w| w[0].1 == sio::PIN_HIGH && w[1].1 == sio::PIN_LOW).map(|w| w[1].0 - w[0].0).collect();
            highs.sort_by(f64::total_cmp);
            highs.dedup();
            eprintln!(
                "{name} {}: {wall:.4} ms wall (best of 5 x 100 ms) per simulated ms, {} edges on GP{pin} in 100 ms, distinct high times (ns) {:?}",
                if reference { "reference (host turn)" } else { "simulated time" },
                edges.len(),
                &highs[..highs.len().min(8)]
            );
        }
    }
}

// ---- Item 2: the family snapshot shares the SRAM pages ---------------------

/// The heap bytes a clone of `host` allocates beyond what it shares with
/// `host` (the kernel's family snapshot and journal pre-image are clones).
fn clone_bytes(host: &PicoHost) -> (usize, usize) {
    use crate::snapshot::HeapBytes;
    let mut w = crate::snapshot::Walk::default();
    let live = host.heap_bytes(&mut w);
    let copy = host.clone();
    (live, copy.heap_bytes(&mut w))
}

#[test]
fn a_family_snapshot_of_a_pico_does_not_copy_its_sram() {
    let mut h = pio_wait_host();
    h.service(1.0, true, |_| Some(false), |_| None);
    let (live, snap) = clone_bytes(&h);
    eprintln!("Pico host: {live} heap bytes live, a clone allocates {snap}");
    // 264 KiB of SRAM (66 pages of 4 KiB) and the 16 KiB boot ROM are shared
    // copy-on-write; what is left is the machine's small state (USB DPRAM).
    assert!(snap < 16 * 1024, "a clone allocates {snap} bytes");
    // Copy-on-write: a store after the clone copies one page, and the clone
    // keeps the old byte.
    let copy = h.clone();
    h.board.m.write_u32(0x2000_8000, 0x1234_5678);
    assert_eq!(copy.board.m.peek_u32(0x2000_8000), 0);
    assert_eq!(h.board.m.peek_u32(0x2000_8000), 0x1234_5678);
}
