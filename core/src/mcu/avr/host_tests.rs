//! `BoardHost` (W4-AVR P2): the run-ahead board in simulated time, driven
//! the way a kernel device timer drives it.

use super::board::AvrBoard;
use super::board::Stop;
use super::gpio::PinState;
use super::host::{BoardHost, CLOCK_HZ};
use super::periph_tests::hex_words;

const BLINK: &str = include_str!("../../../../test/sim/engine/__fixtures__/blink.hex");
const PIN_ECHO: &str = include_str!("../../../../test/sim/engine/__fixtures__/pin_echo.hex");

/// Runs `host` timer to timer until `end`, recording every shown change of
/// board pin `pin` as (time, state). `power(t)` and `level(t, pin)` are the
/// circuit.
fn run(host: &mut BoardHost, end: f64, pin: usize, power: impl Fn(f64) -> bool, level: impl Fn(f64, usize) -> bool, extra: &[f64]) -> Vec<(f64, PinState)> {
    let mut out = Vec::new();
    let mut last = host.shown(pin);
    let mut now = 0.0;
    let mut extra = extra.to_vec();
    loop {
        host.service(now, power(now), |p| level(now, p), |_| Some(0.0));
        if host.shown(pin) != last {
            last = host.shown(pin);
            out.push((now, last));
        }
        // The kernel's other events: the power changes the test makes.
        let next = host.next_time().unwrap_or(f64::INFINITY);
        let ext = extra.first().copied().unwrap_or(f64::INFINITY);
        now = if ext <= next { extra.remove(0) } else { next };
        if now > end {
            return out;
        }
    }
}

fn plain_edges(hex: &str, end: f64, pin: u8) -> Vec<(f64, PinState)> {
    let mut b = AvrBoard::new(hex_words(hex));
    while b.advance((end * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    b.take_edges().into_iter().filter(|e| e.pin == pin).map(|e| (e.cycle as f64 / CLOCK_HZ, e.state)).collect()
}

#[test]
fn blink_shows_each_edge_at_its_cycle_time() {
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    let got = run(&mut host, 3.0, 13, |_| true, |_, _| false, &[]);
    let want = plain_edges(BLINK, 3.0, 13);
    assert!(want.len() >= 5, "blink toggles D13: {want:?}");
    assert_eq!(got, want);
}

/// R176 (EDGEIC6; was freeze-and-resume, every edge after the outage slid
/// by its length): the outage resets the board, so at power-up its pins are
/// inputs again and the sketch starts over from address 0 after the start-up
/// from reset.
#[test]
fn a_power_outage_resets_the_board_and_the_sketch_starts_over_after_the_start_up() {
    let (off, on) = (1.2, 1.7);
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    let got = run(&mut host, 4.0, 13, |t| !(off..on).contains(&t), |_, _| false, &[off, on]);
    let mut want: Vec<_> = plain_edges(BLINK, 4.0, 13).into_iter().filter(|(t, _)| *t < off).collect();
    want.push((on, PinState::Input));
    want.extend(plain_edges(BLINK, 4.0, 13).into_iter().map(|(t, s)| (t + on + super::host::AVR_START_UP_S, s)).filter(|(t, _)| *t <= 4.0));
    assert!(want.len() >= 6, "{want:?}");
    assert_eq!(got.len(), want.len(), "{got:?} vs {want:?}");
    for (g, w) in got.iter().zip(&want) {
        assert_eq!(g.1, w.1);
        assert!((g.0 - w.0).abs() < 1e-9, "{g:?} vs {w:?}");
    }
}

/// EDGEIC6b: an outage of no time is none. A load settle's frozen passes
/// evaluate the board before its supply is solved, so a reload reads it
/// unpowered and then powered at one instant; classic, which judges the
/// solved step, sees no outage, and the board must not reset there.
#[test]
fn an_unpowered_read_and_a_powered_one_at_the_same_instant_reset_nothing() {
    let blip = 1.2;
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    let mut got = Vec::new();
    let mut last = host.shown(13);
    let mut now = 0.0;
    let mut blipped = false;
    while now <= 3.0 {
        if !blipped && now >= blip {
            host.service(blip, false, |_| false, |_| Some(0.0));
            blipped = true;
            now = blip;
        }
        host.service(now, true, |_| false, |_| Some(0.0));
        if host.shown(13) != last {
            last = host.shown(13);
            got.push((now, last));
        }
        let next = host.next_time().unwrap_or(f64::INFINITY);
        now = if !blipped && blip < next { blip } else { next };
    }
    assert!(blipped);
    assert_eq!(got, plain_edges(BLINK, 3.0, 13));
}

#[test]
fn an_input_read_takes_the_level_at_its_instant() {
    // pin_echo: D13 follows D2. D2 goes high at 20 ms.
    let mut host = BoardHost::new(hex_words(PIN_ECHO), 0.0);
    let got = run(&mut host, 0.05, 13, |_| true, |t, p| p == 2 && t >= 0.02, &[]);
    let high = got.iter().find(|e| e.1 == PinState::High).expect("D13 goes high");
    assert!(high.0 >= 0.02 && high.0 < 0.0201, "D13 follows D2 within one loop pass: {got:?}");
    assert!(got.iter().all(|e| e.0 >= 0.02 || e.1 != PinState::High));
}

/// P3-c: the kernel journals a board by cloning its family state every
/// instant, so the clone must share the flash (and the per-word read table
/// built from it) rather than copy 32 KB.
#[test]
fn a_cloned_board_shares_its_flash() {
    let host = BoardHost::new(hex_words(BLINK), 0.0);
    let copy = host.clone();
    assert!(std::rc::Rc::ptr_eq(&host.board.cpu.prog, &copy.board.cpu.prog));
    assert!(host.board.shares_read_table(&copy.board));
}

/// P3-c: an ADC channel the host has no volts for (the Uno's a6/a7) is never
/// set, as classic never sets it.
#[test]
fn an_unbonded_adc_channel_is_left_alone() {
    // ldi r17,0x87 ; sts ADCSRA,r17 ; ldi r16,0xC7 ; sts ADCSRA,r16 ; rjmp .-2:
    // one conversion started on channel 0, then a spin.
    let prog = vec![0xE817, 0x9310, 0x007A, 0xEC07, 0x9300, 0x007A, 0xCFFF];
    let mut host = BoardHost::new(prog, 0.0);
    host.board.cpu.set_adc_channel(6, 1.25);
    let seen = std::cell::Cell::new(0);
    let mut now = 0.0;
    while now < 0.01 {
        host.service(now, true, |_| false, |ch| {
            seen.set(seen.get() + 1);
            (ch < 6).then_some(0.5)
        });
        now = host.next_time().unwrap_or(now + 1e-3).max(now + 1e-6);
    }
    assert!(seen.get() > 0, "the program starts a conversion");
    assert_eq!(host.board.cpu.p.adc.as_ref().unwrap().channel_values[6], 1.25);
    assert_eq!(host.board.cpu.p.adc.as_ref().unwrap().channel_values[0], 0.5);
}

const INT_EDGES: &str = include_str!("../../../../test/sim/engine/__fixtures__/int_edges.hex");
const PCINT_B: &str = include_str!("../../../../test/sim/engine/__fixtures__/pcint_b.hex");

/// Serves `host` at its own timers until `end`, with `level(t, pin)` the
/// circuit, plus one extra service at `cross` (the instant a kernel crossing
/// watch would evaluate the board); returns each shown change of `pin`.
fn run_crossing(host: &mut BoardHost, end: f64, cross: f64, pin: usize, level: impl Fn(f64, usize) -> bool) -> Vec<(f64, PinState)> {
    run(host, end, pin, |_| true, level, &[cross])
}

/// P3b: INT0 on D2 (RISING, D4/D5 pulled up) with an empty loop: the program
/// never reads D2, so only the interrupt can answer it. A rise inside the
/// board's run-ahead window is replayed to its instant: the ISR's D13 edge
/// follows the rise by the interrupt latency, not by up to the 1 ms horizon.
#[test]
fn an_int0_rise_inside_the_run_ahead_is_taken_at_its_instant() {
    let cross = 0.0503217;
    let mut host = BoardHost::new(hex_words(INT_EDGES), 0.0);
    let edges = run_crossing(&mut host, 0.06, cross, 13, |t, p| match p {
        2 => t >= cross,
        4 | 5 => true,
        _ => false,
    });
    assert_eq!(host.board.interrupt_inputs(), 1 << 2, "INT0 enabled on D2, an input");
    let highs: Vec<f64> = edges.iter().filter(|e| e.1 == PinState::High).map(|e| e.0).collect();
    assert_eq!(highs.len(), 1, "one rise, one interrupt: {edges:?}");
    let lag = highs[0] - cross;
    assert!(lag > 0.0 && lag < 20e-6, "the ISR's D13 edge {lag} s after the rise");
}

/// P3b: the same rise with D5 grounded (FALLING): no interrupt; the fall
/// after it is one.
#[test]
fn int0_falling_ignores_the_rise_and_takes_the_fall() {
    let (up, down) = (0.0302, 0.0451);
    let mut host = BoardHost::new(hex_words(INT_EDGES), 0.0);
    let mut extra = vec![up, down];
    let mut now = 0.0;
    let mut highs = Vec::new();
    let mut last = host.shown(13);
    while now <= 0.05 {
        host.service(now, true, |p| match p { 2 => now >= up && now < down, 4 => true, _ => false }, |_| Some(0.0));
        if host.shown(13) != last {
            last = host.shown(13);
            highs.push(now);
        }
        let next = host.next_time().unwrap();
        now = if extra.first().is_some_and(|&x| x <= next) { extra.remove(0) } else { next };
    }
    // pinMode(13, OUTPUT) is the first change (Input to Low); then the ISR's.
    highs.retain(|&t| t > up);
    assert_eq!(highs.len(), 1, "only the fall interrupts: {highs:?}");
    assert!(highs[0] > down && highs[0] - down < 20e-6, "{highs:?}");
}

/// P3b: a pin-change interrupt on D8 (PB0) toggles D7 at each change, both
/// directions, each at its instant.
#[test]
fn a_pcint_on_port_b_answers_each_change_at_its_instant() {
    let (up, down) = (0.0201234, 0.0337);
    let mut host = BoardHost::new(hex_words(PCINT_B), 0.0);
    assert_eq!(host.board.interrupt_inputs(), 0, "nothing enabled before setup runs");
    let mut extra = vec![up, down];
    let mut now = 0.0;
    let mut changes = Vec::new();
    let mut last = host.shown(7);
    while now <= 0.04 {
        host.service(now, true, |p| p == 8 && now >= up && now < down, |_| Some(0.0));
        if host.shown(7) != last {
            last = host.shown(7);
            changes.push(now);
        }
        let next = host.next_time().unwrap();
        now = if extra.first().is_some_and(|&x| x <= next) { extra.remove(0) } else { next };
    }
    assert_eq!(host.board.interrupt_inputs(), 1 << 8, "PCINT0 on D8");
    // pinMode(7, OUTPUT) is a drive change too; the ISR's toggles follow.
    let isr: Vec<f64> = changes.into_iter().filter(|&t| t > up).collect();
    assert_eq!(isr.len(), 2, "{isr:?}");
    assert!(isr[0] - up > 0.0 && isr[0] - up < 20e-6, "{isr:?}");
    assert!(isr[1] - down > 0.0 && isr[1] - down < 20e-6, "{isr:?}");
}

/// W4AVR-16 (0d), information only: what one run-ahead checkpoint (a board
/// clone, flash shared) costs.
#[test]
#[ignore]
fn checkpoint_clone_cost() {
    let host = BoardHost::new(hex_words(INT_EDGES), 0.0);
    let n = 200_000;
    let t = std::time::Instant::now();
    let mut keep = 0usize;
    for _ in 0..n {
        let c = std::hint::black_box(host.board.clone());
        keep += c.cpu.data.len();
    }
    let ns = t.elapsed().as_nanos() as f64 / n as f64;
    eprintln!("CLONE {ns:.1} ns per board clone (data {} B, {keep})", host.board.cpu.data.len());
}

/// W4AVR-16 (0d), information only: a busy Nano (D3 echoed on D13, so it
/// stops at every read) with and without INT0 attached, host time per
/// simulated second. The difference is the checkpoint clones.
#[test]
#[ignore]
fn busy_nano_interrupt_checkpoint_cost() {
    for (name, hex) in [("noint", include_str!("../../../../test/sim/engine/__fixtures__/busy_noint.hex")), ("int", include_str!("../../../../test/sim/engine/__fixtures__/busy_int.hex"))] {
        let mut host = BoardHost::new(hex_words(hex), 0.0);
        run(&mut host, 0.05, 13, |_| true, |_, _| false, &[]);
        let t = std::time::Instant::now();
        let edges = run(&mut host, 0.55, 13, |_| true, |now, p| p == 3 && (now * 1000.0) as u64 % 2 == 1, &[]);
        eprintln!("BUSY {name}: {:.1} ms per sim s, {} D13 edges", t.elapsed().as_secs_f64() * 2000.0, edges.len());
    }
}

/// W4AVR-26/28, information only: the serial receiver on a busy Nano
/// (busy_noint, a read every few cycles), an idle one (nano_idle) and a
/// real busy sketch with Serial.begin(115200) (busy_serial, W4AVR-28), host
/// ms per simulated second, best of 5. "rx" sets UCSR0B's RXEN as
/// Serial.begin does (busy_noint/nano_idle; UBRR left 0), or keeps
/// busy_serial's on (rx=false clears it after setup). No byte arrives, so
/// the receiver's bookkeeping is the only difference.
#[test]
#[ignore]
fn serial_receiver_checkpoint_cost() {
    let cases = [
        ("busy", include_str!("../../../../test/sim/engine/__fixtures__/busy_noint.hex")),
        ("idle", include_str!("../../../../test/sim/engine/__fixtures__/nano_idle.hex")),
        ("busy_serial", include_str!("../../../../test/sim/engine/__fixtures__/busy_serial.hex")),
    ];
    for (name, hex) in cases {
        for rx in [false, true] {
            let mut best = f64::INFINITY;
            for _ in 0..5 {
                let mut host = BoardHost::new(hex_words(hex), 0.0);
                run(&mut host, 0.05, 13, |_| true, |_, _| false, &[]);
                if rx {
                    host.board.cpu.data[0xC1] |= 0x10;
                } else {
                    host.board.cpu.data[0xC1] &= !0x10;
                }
                let t = std::time::Instant::now();
                run(&mut host, 0.55, 13, |_| true, |now, p| p == 3 && (now * 1000.0) as u64 % 2 == 1, &[]);
                best = best.min(t.elapsed().as_secs_f64() * 2000.0);
                assert_eq!(host.board.cpu.usart_rx_enable(), rx);
            }
            eprintln!("SERIALCP {name} rx={rx}: {best:.2} ms per sim s");
        }
    }
}

/// W4AVR-28: a debug read (ops 9 and 10) of a running board that has run
/// ahead is the board at the engine's instant (the first instruction
/// boundary at or after its cycle, where classic's lock-stepped board
/// stands): its checkpoint replayed there with the levels its log gave.
/// busy_noint stops at every PIN read and D3 changes each millisecond, so
/// the log carries many reads with both levels. The reference is a plain
/// board given D3's level at each read's own time, as the host gives it.
#[test]
fn a_debug_read_of_a_running_board_is_the_board_at_the_engine_time() {
    let prog = hex_words(include_str!("../../../../test/sim/engine/__fixtures__/busy_noint.hex"));
    let level = |t: f64| (t * 1000.0) as u64 % 2 == 1;
    let reference = |target: u64| {
        let mut b = AvrBoard::new(prog.clone());
        while b.advance(target, false) == Stop::InputRead {
            let v = level(b.cpu.cycles as f64 / CLOCK_HZ);
            for pin in 0..super::board::BOARD_PINS {
                if matches!(b.drive_state(pin), PinState::Input | PinState::InputPullUp) {
                    b.set_input(pin, pin == 3 && v);
                }
            }
        }
        b
    };
    let probes: Vec<f64> = (1..60).map(|k| k as f64 * 0.000_137 + 0.000_013_3).collect();
    let mut host = BoardHost::new(prog.clone(), 0.0);
    let (mut now, mut next_probe, mut checked, mut ahead) = (0.0, 0, 0, 0);
    while next_probe < probes.len() {
        host.service(now, true, |p| p == 3 && level(now), |_| Some(0.0));
        let next = host.next_time().expect("powered");
        while next_probe < probes.len() && probes[next_probe] < next {
            let t = probes[next_probe];
            next_probe += 1;
            if t < now {
                continue;
            }
            let target = (t * CLOCK_HZ - 1e-6).ceil() as u64;
            ahead += usize::from(host.board.cpu.cycles > target);
            let (mut snap, mut data) = (Vec::new(), Vec::new());
            host.call(t, 9, &[], &mut snap).unwrap();
            host.call(t, 10, &[0.0, 2304.0], &mut data).unwrap();
            let want = reference(target);
            assert_eq!(snap[..4], [f64::from(want.cpu.pc as u32 * 2), f64::from(want.cpu.sp()), f64::from(want.cpu.sreg()), want.cpu.cycles as f64], "at {t}");
            let want_data: Vec<f64> = want.cpu.read_data_range(0, 2304).into_iter().map(f64::from).collect();
            assert_eq!(data, want_data, "at {t}");
            checked += 1;
        }
        now = next;
    }
    assert!(checked > 40 && ahead > 40, "checked {checked}, ahead {ahead}");
}

const PWM_LEVELS: &str = include_str!("../../../../test/sim/engine/__fixtures__/pwm_levels.hex");

/// W4AVR-21: analogWrite's compare-match outputs (OCnx) reach the host as
/// drive edges dated at their compare-match cycles: every high time and period
/// is the timer's, to the cycle (prescaler 64; timer0 fast PWM, timers 1 and 2
/// 8-bit phase-correct). analogWrite(0)/(255) pins never move after setup.
/// Fast PWM's high time is OCR ticks, as avr8js (classic) computes it: the
/// clear lands on the tick TCNT reaches OCR. The datasheet's (OCR + 1) / 256
/// would be one tick (4 us) longer; classic is the reference (R172).
#[test]
fn analog_write_edges_fall_on_the_timers_compare_matches() {
    // (pin, high cycles, period cycles)
    let cases = [(3usize, 2 * 64 * 64, 510 * 64), (5, 128 * 64, 256 * 64), (9, 2 * 192 * 64, 510 * 64), (11, 2 * 32 * 64, 510 * 64)];
    for (pin, high, period) in cases {
        let mut host = BoardHost::new(hex_words(PWM_LEVELS), 0.0);
        let edges = run(&mut host, 0.03, pin, |_| true, |_, _| false, &[]);
        let cyc = |t: f64| (t * CLOCK_HZ).round() as i64;
        let rises: Vec<i64> = edges.iter().filter(|e| e.1 == PinState::High).map(|e| cyc(e.0)).collect();
        let falls: Vec<i64> = edges.iter().filter(|e| e.1 == PinState::Low).map(|e| cyc(e.0)).collect();
        assert!(rises.len() > 10, "d{pin}: {edges:?}");
        // Skip the first period (setup starts the counter part-way).
        for w in rises[1..].windows(2) {
            assert_eq!(w[1] - w[0], period, "d{pin} period, rises {rises:?}");
        }
        for &r in &rises[1..rises.len() - 1] {
            let f = falls.iter().find(|&&f| f > r).copied().expect("a fall after each rise");
            assert_eq!(f - r, high, "d{pin} high time");
        }
    }
    // pinMode(OUTPUT) then digitalWrite: at most two changes, both in setup.
    for (pin, level) in [(6usize, PinState::Low), (10, PinState::High)] {
        let mut host = BoardHost::new(hex_words(PWM_LEVELS), 0.0);
        let edges = run(&mut host, 0.03, pin, |_| true, |_, _| false, &[]);
        assert!(edges.len() <= 2 && edges.iter().all(|e| e.0 < 0.002), "d{pin}: {edges:?}");
        assert_eq!(host.shown(pin), level, "d{pin}");
    }
}

/// W4AVR-31: serves a board at its own timers and at `extra` instants until
/// `end`, D3 the circuit's `level(t)`; with `rewind`, a breakpoint set (op 5,
/// no addresses: a pure rewind to the instant) comes before every service.
/// Returns every pin's shown changes (time, pin, state) and the longest
/// checkpoint log seen.
fn drive_rewinding(prog: &[u16], end: f64, extra: &[f64], level: impl Fn(f64) -> bool, rewind: bool) -> (Vec<(f64, usize, PinState)>, usize) {
    let mut host = BoardHost::new(prog.to_vec(), 0.0);
    let (mut out, mut most) = (Vec::new(), 0);
    let mut last: Vec<PinState> = (0..super::board::BOARD_PINS).map(|p| host.shown(p)).collect();
    let mut extra = extra.to_vec();
    let mut now = 0.0;
    loop {
        if rewind {
            host.call(now, 5, &[], &mut Vec::new()).unwrap();
        }
        host.service(now, true, |p| p == 3 && level(now), |_| Some(0.0));
        most = most.max(host.log_len());
        for (pin, l) in last.iter_mut().enumerate() {
            if host.shown(pin) != *l {
                *l = host.shown(pin);
                out.push((now, pin, *l));
            }
        }
        let next = host.next_time().expect("powered");
        while extra.first().is_some_and(|&t| t <= now) {
            extra.remove(0);
        }
        let ext = extra.first().copied().unwrap_or(f64::INFINITY);
        now = if ext <= next { extra.remove(0) } else { next };
        if now > end {
            return (out, most);
        }
    }
}

/// W4AVR-31 (1): a rewind is invisible: the replay makes the edges the run
/// made, and an edge queued before the checkpoint stays queued, not dropped
/// with the run-ahead's. A timer's compare-match edge is dated at the end of
/// the instruction whose clock tick makes it, so a rewind to a few cycles
/// before it replays to past it (the edge queued, not yet due), the next
/// run-ahead starts a checkpoint there, and a rewind at the edge's own
/// instant then comes back to that checkpoint. Rewinds at every service and
/// 1..6 cycles before every edge show every pin exactly as no rewind does
/// (analogWrite's PWM, and a busy loop echoing D3).
#[test]
fn a_rewind_at_any_instant_shows_the_edges_the_run_shows() {
    let busy = hex_words(include_str!("../../../../test/sim/engine/__fixtures__/busy_noint.hex"));
    let pwm = hex_words(PWM_LEVELS);
    let level = |t: f64| (t * 2703.0) as u64 % 2 == 1;
    for (prog, end) in [(&pwm, 0.0127), (&busy, 0.0127)] {
        let (plain, _) = drive_rewinding(prog, end, &[], level, false);
        let mut grid: Vec<f64> = plain.iter().flat_map(|e| (1..=6).rev().map(move |k| e.0 - k as f64 / CLOCK_HZ)).collect();
        grid.sort_by(f64::total_cmp);
        let (want, _) = drive_rewinding(prog, end, &grid, level, false);
        let (got, _) = drive_rewinding(prog, end, &grid, level, true);
        assert!(want.len() > 30, "edges: {}", want.len());
        assert_eq!(got.len(), want.len());
        assert_eq!(got, want);
    }
}

/// W4AVR-31 (4): the checkpoint is refreshed at a run-ahead's start once its
/// log is long, even with an edge queued, so a slow sketch given many
/// inputs keeps a short log: at most the cap plus what one run-ahead (1 ms)
/// is given.
#[test]
fn a_slow_blink_given_many_inputs_keeps_its_log_short() {
    let prog = hex_words(BLINK);
    let grid: Vec<f64> = (1..20000).map(|k| k as f64 * 25e-6).collect();
    let (edges, most) = drive_rewinding(&prog, 0.4999, &grid, |t| (t * 40000.0) as u64 % 2 == 1, false);
    assert!(most <= 64 + 41, "log {most} long, edges {edges:?}");
}

/// W4AVR-31 (2), R176 (EDGEIC6; was: the byte landed at the power loss's
/// cycle and was echoed after power-up): serial input typed while unpowered
/// reaches a chip held in reset, and the power-up reset rebuilds it, so the
/// byte is never echoed, with or without a rewind (a breakpoint set) after
/// power-up; classic's board, reset at power-up, drops it the same way.
#[test]
fn serial_typed_while_unpowered_is_lost_to_the_reset_at_power_up() {
    let prog = hex_words(include_str!("../../../../test/sim/engine/__fixtures__/serial_echo.hex"));
    let echo = |rewind: bool| {
        let mut host = BoardHost::new(prog.clone(), 0.0);
        let (off, typed, on, end) = (0.0203, 0.021, 0.023, 0.03);
        let mut now = 0.0;
        let mut text = Vec::new();
        let mut events = Vec::new();
        let mut extra = vec![off, typed, on, on + 20e-6];
        loop {
            let powered = !(off..on).contains(&now);
            if now == typed {
                host.call(now, 3, &[f64::from(b'q')], &mut Vec::new()).unwrap();
            }
            if rewind && now == on + 20e-6 {
                host.call(now, 5, &[], &mut Vec::new()).unwrap();
            }
            host.service(now, powered, |_| false, |_| Some(0.0));
            let mut o = Vec::new();
            host.call(now, 1, &[], &mut o).unwrap();
            text.extend(o.into_iter().map(|v| v as u8));
            let mut b = Vec::new();
            host.call(now, 2, &[], &mut b).unwrap();
            events.extend(b[1..].chunks(8).map(|r| (r[1] as u64, r[3] == 1.0, r[4] as u8)));
            let next = host.next_time().unwrap_or(f64::INFINITY);
            let ext = extra.first().copied().unwrap_or(f64::INFINITY);
            now = if ext <= next { extra.remove(0) } else { next };
            if now > end {
                return (text, events);
            }
        }
    };
    let plain = echo(false);
    assert_eq!(plain.0, b"", "nothing echoed: {plain:?}");
    let rewound = echo(true);
    assert_eq!(rewound, plain);
    assert!(plain.1.iter().all(|e| !(e.1 && e.2 == b'Q')), "no echo event: {plain:?}");
}

/// Pauses `host` on its first breakpoint hit: serves its own timers from
/// `from` until paused. Returns the time it paused at.
fn serve_until_paused(host: &mut BoardHost, from: f64) -> f64 {
    let mut now = from;
    loop {
        host.service(now, true, |_| false, |_| Some(0.0));
        let mut p = Vec::new();
        host.call(now, 8, &[], &mut p).unwrap();
        if !p.is_empty() {
            return now;
        }
        now = host.next_time().expect("powered");
        assert!(now < 1.0, "never paused");
    }
}

/// An address blink's loop runs again and again (its delay loop's), found by
/// running a plain board to 10 ms.
fn blink_loop_address() -> u32 {
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance(160_000, false) != Stop::Deadline {}
    b.cpu.pc as u32 * 2
}

/// W4AVR-31 (5a): resumed from a breakpoint, a rewind at the resume instant
/// (the breakpoints set again) replays to the very cycle it resumed at; the
/// instruction there still runs unchecked, as classic's `_resuming`, so the
/// board pauses at the breakpoint's next pass, not again where it stood.
#[test]
fn a_rewind_to_the_resume_cycle_does_not_pause_again_on_the_breakpoint() {
    let a = blink_loop_address();
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    host.call(0.0, 5, &[f64::from(a)], &mut Vec::new()).unwrap();
    let t = serve_until_paused(&mut host, 0.0);
    let mut snap = Vec::new();
    host.call(t, 9, &[], &mut snap).unwrap();
    let paused_cycle = snap[3];
    let resume = t + 1e-3;
    host.call(resume, 7, &[], &mut Vec::new()).unwrap();
    host.service(resume, true, |_| false, |_| Some(0.0));
    host.call(resume, 5, &[f64::from(a)], &mut Vec::new()).unwrap();
    serve_until_paused(&mut host, resume);
    let mut again = Vec::new();
    host.call(resume, 9, &[], &mut again).unwrap();
    assert!(again[3] > paused_cycle, "paused again at cycle {} (resumed at {paused_cycle})", again[3]);
}

/// W4AVR-31 (5b): the breakpoints cleared at the instant a run-ahead's pause
/// on one falls due: classic's step checks the breakpoints it has then
/// (none), so the board runs on.
#[test]
fn a_due_pause_after_the_breakpoints_are_cleared_runs_on() {
    let a = blink_loop_address();
    let mut probe = BoardHost::new(hex_words(BLINK), 0.0);
    probe.call(0.0, 5, &[f64::from(a)], &mut Vec::new()).unwrap();
    let t = serve_until_paused(&mut probe, 0.0);
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    host.call(0.0, 5, &[f64::from(a)], &mut Vec::new()).unwrap();
    let mut now = 0.0;
    while now < t {
        host.service(now, true, |_| false, |_| Some(0.0));
        now = host.next_time().expect("powered");
    }
    assert_eq!(now, t);
    host.call(t, 5, &[], &mut Vec::new()).unwrap();
    host.service(t, true, |_| false, |_| Some(0.0));
    let mut p = Vec::new();
    host.call(t, 8, &[], &mut p).unwrap();
    assert!(p.is_empty(), "paused at {p:?} with no breakpoint");
    assert!(host.next_time().expect("running") > t);
}

/// W4AVR-32: a DHT's power and ambient given after the checkpoint (where
/// the run-ahead board stands) survive a rewind to before them: the replay
/// gives them again, as it gives the pin levels and typed serial input
/// (W4AVR-30's residual: the checkpoint's sensor came back).
#[test]
fn a_rewind_keeps_the_dht_power_and_ambient_given_since_its_checkpoint() {
    use super::dht::{DhtGiven, DhtSensor};
    use super::parts::{pin_port_bit, PinSlot};
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    let (port, bit) = pin_port_bit(2);
    host.board.cpu.set_pin_targets(vec![PinSlot { port, bit, dht: DhtSensor::new(22) }]);
    let now = 1e-4;
    host.service(0.0, true, |_| false, |_| Some(0.0));
    host.service(now, true, |_| false, |_| Some(0.0));
    let ahead = host.board.cpu.cycles;
    assert!(ahead > (now * CLOCK_HZ) as u64, "the board ran ahead of {now}: {ahead}");
    let given = DhtGiven { slot: 0, reset: true, powered: true, since: now, off_at: None, powered_for: 0.0, humidity: 71.5, celsius: -7.8 };
    host.give_dht(&given);
    // Typed input at `now` brings the board back to `now`'s cycle.
    host.serial_input(now, b"x");
    assert!(host.board.cpu.cycles < ahead, "rewound: {} vs {ahead}", host.board.cpu.cycles);
    let dht = &host.board.cpu.p.parts.pins[0].dht;
    assert_eq!((dht.powered, dht.since, dht.humidity, dht.celsius), (true, now, 71.5, -7.8));
    // A replay run past the update gives it at its cycle as well.
    let gen = dht.generation;
    host.service(2e-3, true, |_| false, |_| Some(0.0));
    host.serial_input(2e-3, b"y");
    let dht = &host.board.cpu.p.parts.pins[0].dht;
    assert_eq!((dht.powered, dht.humidity, dht.generation), (true, 71.5, gen));
}

/// W4AVR-33: a BMP280's power and ambient given since a checkpoint survive
/// the rewind (and a replay past them), as the DHT's do.
#[test]
fn a_rewind_keeps_the_bmp280_power_and_ambient_given_since_its_checkpoint() {
    use super::bmp280::{Bmp280, Bmp280Given};
    use super::parts::I2cPart;
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    host.board.cpu.p.parts.i2c.push(I2cPart::Bmp280(Bmp280::new(0x77)));
    let now = 1e-4;
    host.service(0.0, true, |_| false, |_| Some(0.0));
    host.service(now, true, |_| false, |_| Some(0.0));
    let ahead = host.board.cpu.cycles;
    assert!(ahead > (now * CLOCK_HZ) as u64, "the board ran ahead of {now}: {ahead}");
    host.give_bmp280(&Bmp280Given { index: 0, reset: true, powered: true, off_at: None, celsius: -12.5, pascals: 90000.0 });
    // Typed input at `now` brings the board back to `now`'s cycle.
    host.serial_input(now, b"x");
    assert!(host.board.cpu.cycles < ahead, "rewound: {} vs {ahead}", host.board.cpu.cycles);
    let I2cPart::Bmp280(b) = &host.board.cpu.p.parts.i2c[0] else { unreachable!() };
    assert_eq!((b.powered, b.celsius, b.pascals), (true, -12.5, 90000.0));
    // A replay run past the update gives it at its cycle as well.
    host.service(2e-3, true, |_| false, |_| Some(0.0));
    host.serial_input(2e-3, b"y");
    let I2cPart::Bmp280(b) = &host.board.cpu.p.parts.i2c[0] else { unreachable!() };
    assert_eq!((b.powered, b.celsius, b.pascals), (true, -12.5, 90000.0));
}

/// W4AVR-34: an SSD1306's power given since a checkpoint survives the rewind
/// (and a replay past it), as the BMP280's does.
#[test]
fn a_rewind_keeps_the_ssd1306_power_given_since_its_checkpoint() {
    use super::parts::I2cPart;
    use super::ssd1306::{Ssd1306, Ssd1306Given};
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    host.board.cpu.p.parts.i2c.push(I2cPart::Ssd1306(Ssd1306::new(0x3c, 64)));
    let now = 1e-4;
    host.service(0.0, true, |_| false, |_| Some(0.0));
    host.service(now, true, |_| false, |_| Some(0.0));
    let ahead = host.board.cpu.cycles;
    assert!(ahead > (now * CLOCK_HZ) as u64, "the board ran ahead of {now}: {ahead}");
    host.give_ssd1306(&Ssd1306Given { index: 0, reset: true, powered: true, off_at: None });
    host.serial_input(now, b"x");
    assert!(host.board.cpu.cycles < ahead, "rewound: {} vs {ahead}", host.board.cpu.cycles);
    let I2cPart::Ssd1306(d) = &host.board.cpu.p.parts.i2c[0] else { unreachable!() };
    assert!(d.powered);
    host.service(2e-3, true, |_| false, |_| Some(0.0));
    host.serial_input(2e-3, b"y");
    let I2cPart::Ssd1306(d) = &host.board.cpu.p.parts.i2c[0] else { unreachable!() };
    assert!(d.powered);
}

/// W4AVR-35: a byte typed at the time of the last drain (a host that
/// drains each frame and then types, as the app does) starts its receive
/// at the cycle that drain handed out up to; the next drain still hands
/// its rx event out, once, as classic's does. The drain marks dropped it:
/// they kept only events past the mark cycle.
#[test]
fn a_byte_typed_right_after_a_drain_keeps_its_rx_event() {
    let prog = hex_words(include_str!("../../../../test/sim/engine/__fixtures__/serial_echo.hex"));
    for typed in [0.021, 0.0213, 0.02130625] {
        let mut host = BoardHost::new(prog.clone(), 0.0);
        let mut now = 0.0;
        let mut events = Vec::new();
        let mut text = Vec::new();
        let mut extra = vec![typed];
        while now <= 0.03 {
            host.service(now, true, |_| false, |_| Some(0.0));
            let mut o = Vec::new();
            host.call(now, 1, &[], &mut o).unwrap();
            text.extend(o.into_iter().map(|v| v as u8));
            let mut b = Vec::new();
            host.call(now, 2, &[], &mut b).unwrap();
            events.extend(b[1..].chunks(8).map(|r| (r[1] as u64, r[3] == 1.0, r[4] as u8)));
            if now == typed {
                host.call(now, 3, &[f64::from(b'q')], &mut Vec::new()).unwrap();
            }
            let next = host.next_time().unwrap_or(f64::INFINITY);
            let ext = extra.first().copied().unwrap_or(f64::INFINITY);
            let step = next.min(now + 1e-4);
            now = if ext <= step { extra.remove(0) } else { step };
        }
        assert_eq!(text, b"Q", "typed at {typed}: echoed {text:?}");
        let rx: Vec<_> = events.iter().filter(|e| !e.1 && e.2 == b'q').collect();
        assert_eq!(rx.len(), 1, "typed at {typed}: the rx events {events:?}");
        let at = (typed * CLOCK_HZ).round() as u64;
        assert!(rx[0].0 >= at && rx[0].0 < at + 100, "typed at {typed} (cycle {at}): rx at {}", rx[0].0);
    }
}

const HD44780_HELLO: &str = include_str!("../../../../test/sim/engine/__fixtures__/hd44780_hello.hex");

/// W4AVR-38: an HD44780 on D8 (RS), D9 (E) and D4-D7 hears the
/// LiquidCrystal sketch through the host's shown edges (`heard`) and shows
/// classic wave8-hd44780.test.ts' closed form.
#[test]
fn an_lcd_on_the_pins_hears_the_hello_sketch() {
    use super::hd44780::{Hd44780State, LcdSlot, D0, E, NO_PIN, ROLES, RS};
    let mut host = BoardHost::new(hex_words(HD44780_HELLO), 0.0);
    let mut pins = [NO_PIN; ROLES];
    pins[RS] = 8;
    pins[E] = 9;
    for i in 4..8 {
        pins[D0 + i] = i as u8;
    }
    let mut slot = LcdSlot { pins, key: 0, st: Hd44780State::default() };
    host.heard_mask = slot.mask();
    let (mut now, mut heard) = (0.0, 0);
    while now <= 0.2 {
        host.service(now, true, |_| false, |_| Some(0.0));
        for (_, pin, ps) in host.heard.drain(..) {
            heard += 1;
            if let Some(r) = slot.role_of(pin) {
                slot.st.apply(r, ps == PinState::High);
            }
        }
        now = host.next_time().unwrap_or(f64::INFINITY).min(now + 1e-3);
    }
    let text: String = slot.st.lines().iter().map(|&c| c as char).collect();
    assert_eq!(text, format!("Hello, World!   {}", " ".repeat(16)), "after {heard} edges");
    assert!(slot.st.display_on && slot.st.four_bit);
}

const MAX7219_FRAME: &str = include_str!("../../../../test/sim/engine/__fixtures__/max7219_frame.hex");

/// W4AVR-39: the max7219_frame sketch (DIN D11, CLK D13, CS D10) on a host,
/// its shown edges decoded by a MAX7219 slot (classic
/// wave8-max7219.test.ts' closed form).
#[test]
fn a_max7219_on_the_pins_hears_the_frame_sketch() {
    use super::max7219::{Max7219State, MxSlot};
    let mut host = BoardHost::new(hex_words(MAX7219_FRAME), 0.0);
    let mut slot = MxSlot { pins: [11, 13, 10], st: Max7219State::default() };
    host.heard_mask = slot.mask();
    let (mut now, mut heard) = (0.0, 0);
    while now <= 0.05 {
        host.service(now, true, |_| false, |_| Some(0.0));
        for (_, pin, ps) in host.heard.drain(..) {
            heard += 1;
            if let Some(r) = slot.role_of(pin) {
                slot.st.apply(r, ps == PinState::High);
            }
        }
        now = host.next_time().unwrap_or(f64::INFINITY).min(now + 1e-3);
    }
    assert_eq!(slot.st.display(true), ([0x3c, 0x42, 0x99, 0, 0, 0, 0, 0x81], 8, true), "after {heard} edges");
}

/// W4AVR-46: a board unpowered at `off` stands there (classic's stops
/// stepping); the cycles it ran ahead past `off` have not happened yet, so a
/// drain after the outage hands out nothing dated past `off` (they come out,
/// slid by the outage, once the power is back and the engine reaches them).
/// Serial output and bus events drain the same way.
#[test]
fn a_drain_while_unpowered_hands_out_nothing_past_the_power_loss() {
    const SERIAL_COUNTER: &str = include_str!("../../../../test/sim/engine/__fixtures__/serial_counter.hex");
    let off = 0.05;
    let mut host = BoardHost::new(hex_words(SERIAL_COUNTER), 0.0);
    run(&mut host, 0.1, 13, |t| t < off, |_, _| false, &[off, 0.1, 0.2]);
    assert!(host.board.cpu.cycles > (off * CLOCK_HZ) as u64, "the board ran ahead past the power loss");
    let (events, _) = host.bus_take(0.1);
    let bytes = host.serial_take(0.1);
    // The plain board, run to exactly the power loss: what classic's has.
    let mut plain = AvrBoard::new(hex_words(SERIAL_COUNTER));
    while plain.advance((off * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    // RESETAREF4 item 2: the bus events agree with the bytes: the frame the
    // power loss cut is no event either.
    let off_cycle = (off * CLOCK_HZ) as u64;
    let want = plain.cpu.p.bus.events.iter().filter(|e| e.cycle() <= off_cycle && !cut_at(e, off_cycle)).count();
    assert!(want > 10, "the sketch prints before the power loss: {want}");
    assert_eq!(plain.cpu.p.bus.events.iter().filter(|e| e.cycle() <= off_cycle && cut_at(e, off_cycle)).count(), 1, "the power loss falls inside a frame");
    assert!(events.iter().all(|(t, _)| *t <= off), "an event dated past the power loss: {:?}", events.last().map(|e| e.0));
    assert_eq!(events.len(), want);
    // RESETAREF3 item 2: a byte reaches the host only if its frame ended by
    // the power loss (a frame the loss cuts was never sent whole).
    assert_eq!(bytes.len(), sent_by(&plain, (off * CLOCK_HZ) as u64), "one byte per UART frame ended by the power loss");
}

/// RESETAREF4 item 2: a UART frame the program sent still on the wire at
/// `cycle` (cut there by a hold).
fn cut_at(e: &super::bus::BusEvent, cycle: u64) -> bool {
    matches!(*e, super::bus::BusEvent::Uart { tx: true, cycle: c, cycles, .. } if c + cycles as u64 > cycle)
}

/// RESETAREF3 item 2: the UART frames `board` sent that ended by `cycle`.
fn sent_by(board: &AvrBoard, cycle: u64) -> usize {
    board.cpu.p.bus.events.iter().filter(|e| matches!(e, super::bus::BusEvent::Uart { tx: true, cycle: c, cycles, .. } if c + *cycles as u64 <= cycle)).count()
}

/// W4AVR-46, R176 (EDGEIC6; was: the events held over an outage came out
/// slid by its length): the events made before the power loss come out as
/// they were; the outage resets the board, so after the power-up and the
/// start-up from reset the sketch prints from its start again. None lost or
/// doubled.
#[test]
fn events_before_an_outage_keep_their_times_and_the_sketch_prints_anew_after_it() {
    const SERIAL_COUNTER: &str = include_str!("../../../../test/sim/engine/__fixtures__/serial_counter.hex");
    let (off, on, end) = (0.05, 0.08, 0.25);
    let mut host = BoardHost::new(hex_words(SERIAL_COUNTER), 0.0);
    run(&mut host, 0.07, 13, |t| t < off, |_, _| false, &[off, 0.07, 1.0]);
    let (mut events, _) = host.bus_take(0.07);
    let mut bytes = host.serial_take(0.07);
    run_from(&mut host, on, end, &[on, end, 1.0]);
    events.extend(host.bus_take(end).0);
    bytes.extend(host.serial_take(end));
    // RESETAREF4 item 2: up to the power loss, less the frame it cut (`held`);
    // a drain of a running board takes a frame by its start, as before.
    let plain_times = |upto: f64, held: bool| {
        let mut plain = AvrBoard::new(hex_words(SERIAL_COUNTER));
        let ran = (upto * CLOCK_HZ) as u64;
        while plain.advance(ran, false) != Stop::Deadline {}
        plain.cpu.p.bus.events.iter().filter(|e| e.cycle() <= ran && !(held && cut_at(e, ran))).map(|e| e.cycle() as f64 / CLOCK_HZ).collect::<Vec<f64>>()
    };
    let boot = on + super::host::AVR_START_UP_S;
    let mut want = plain_times(off, true);
    let before = want.len();
    want.extend(plain_times(end - boot, false).into_iter().map(|t| t + boot));
    assert!(before > 10 && want.len() > before + 10, "{before} then {}", want.len());
    assert_eq!(events.len(), want.len());
    // RESETAREF3 item 2: the frame the power loss cut is no byte;
    // RESETAREF4 item 2: nor an event (`want` leaves it out).
    let mut plain = AvrBoard::new(hex_words(SERIAL_COUNTER));
    let off_cycle = (off * CLOCK_HZ) as u64;
    while plain.advance(off_cycle, false) != Stop::Deadline {}
    assert_eq!(before, sent_by(&plain, off_cycle));
    assert_eq!(plain.cpu.p.bus.events.iter().filter(|e| e.cycle() <= off_cycle && cut_at(e, off_cycle)).count(), 1, "the power loss falls inside a frame");
    assert_eq!(bytes.len(), want.len());
    for ((g, _), w) in events.iter().zip(&want) {
        assert!((g - w).abs() < 1e-9, "{g} vs {w}");
    }
}

/// `run` from `start`, powered throughout.
fn run_from(host: &mut BoardHost, start: f64, end: f64, extra: &[f64]) {
    let mut now = start;
    let mut extra: Vec<f64> = extra.iter().copied().filter(|&t| t > start).collect();
    while now <= end {
        host.service(now, true, |_| false, |_| Some(0.0));
        let next = host.next_time().unwrap_or(f64::INFINITY);
        let ext = extra.first().copied().unwrap_or(f64::INFINITY);
        now = if ext <= next { extra.remove(0) } else { next };
    }
}

/// W4AVR-43: a host driven as the kernel drives it, with an evaluation at
/// every change of D3's level (`changes`, or the board's own D13 edge when
/// `feedback` wires D13 inverted back onto D3) and at every timer: each
/// pin's shown changes (time, pin, state) and how many evaluations ran.
fn drive_batched(prog: &[u16], end: f64, changes: &[f64], level: impl Fn(f64) -> bool, feedback: bool, batch: bool) -> (Vec<(f64, usize, PinState)>, usize) {
    let mut host = BoardHost::new(prog.to_vec(), 0.0);
    if batch {
        host.set_event_pins((1 << super::board::BOARD_PINS) - 1);
    }
    let mut out = Vec::new();
    let mut last: Vec<PinState> = (0..super::board::BOARD_PINS).map(|p| host.shown(p)).collect();
    let mut changes = changes.to_vec();
    let (mut now, mut evaluations) = (0.0, 0);
    loop {
        // The kernel's deltas at one instant: the board is evaluated again
        // while what it shows moves the level it reads.
        loop {
            let v = if feedback { host.shown(13) != PinState::High } else { level(now) };
            host.service(now, true, |p| p == 3 && v, |_| Some(0.0));
            evaluations += 1;
            let mut moved = false;
            for (pin, l) in last.iter_mut().enumerate() {
                if host.shown(pin) != *l {
                    *l = host.shown(pin);
                    out.push((now, pin, *l));
                    moved = true;
                }
            }
            if !(feedback && moved) {
                break;
            }
        }
        while changes.first().is_some_and(|&t| t <= now) {
            changes.remove(0);
        }
        let next = host.next_time().expect("powered");
        let change = changes.first().copied().unwrap_or(f64::INFINITY);
        now = if change <= next { changes.remove(0) } else { next };
        if now > end {
            return (out, evaluations);
        }
    }
}

/// W4AVR-43: a busy loop reading inputs whose level moves only at
/// evaluations reads without stopping, and shows every pin exactly as the
/// board stopping at each read does: D3 changing off the cycle grid, on it,
/// and at the instant of the board's own D13 edge (D13 wired back onto D3).
#[test]
fn batched_reads_show_the_edges_read_stops_show() {
    let busy = hex_words(include_str!("../../../../test/sim/engine/__fixtures__/busy_noint.hex"));
    let echo = hex_words(PIN_ECHO);
    let end = 0.0127;
    let off_grid: Vec<f64> = (1..40).map(|k| k as f64 * 3.1e-4 + 7.3e-7).collect();
    let on_grid: Vec<f64> = (1..40).map(|k| (k * 4999) as f64 / CLOCK_HZ).collect();
    for prog in [&busy, &echo] {
        for changes in [&off_grid, &on_grid] {
            let level = |t: f64| changes.iter().filter(|&&c| c <= t).count() % 2 == 1;
            let (want, stops) = drive_batched(prog, end, changes, level, false, false);
            let (got, batched) = drive_batched(prog, end, changes, level, false, true);
            assert!(want.len() > 30, "edges: {}", want.len());
            assert_eq!(got, want);
            assert!(batched * 20 < stops, "evaluations: {batched} batched, {stops} stopping");
        }
    }
    let (want, _) = drive_batched(&busy, end, &[], |_| false, true, false);
    let (got, _) = drive_batched(&busy, end, &[], |_| false, true, true);
    assert!(want.len() > 30, "D13 oscillates through D3: {}", want.len());
    assert_eq!(got, want);
}

/// W4AVR-45 (1): a reload carrying the board onto another circuit gives it
/// that circuit's mask at the cycle the board ran ahead to (`ics.rs`'s
/// carry). A change at an earlier instant rewinds the board below that
/// cycle, from a checkpoint that still holds the old program's mask; the
/// rewound board must keep the new one (here 0: stop at every read).
#[test]
fn a_rewind_below_a_carried_mask_change_keeps_the_new_mask() {
    let busy = hex_words(include_str!("../../../../test/sim/engine/__fixtures__/busy_noint.hex"));
    let mut host = BoardHost::new(busy, 0.0);
    host.set_event_pins((1 << super::board::BOARD_PINS) - 1);
    host.service(0.0, true, |_| false, |_| Some(0.0));
    host.service(2.0e-3, true, |_| false, |_| Some(0.0));
    let ahead = host.board.cpu.cycles;
    assert!(host.board.batched_read_end() > (2.5e-3 * CLOCK_HZ) as u64, "the board read past 2.5 ms batched (it stands at {ahead})");
    host.set_event_pins(0);
    host.service(2.5e-3, true, |p| p == 3, |_| Some(0.0));
    assert!(host.board.cpu.cycles < ahead, "the change at 2.5 ms rewound the board");
    assert_eq!(host.event_pins(), 0, "the rewound board keeps the carried mask");
}

/// EDGEIC5c: the start-up from reset is a whole number of cycles (16K CK +
/// 14 CK + 65 ms at 16 MHz = 1,056,398), so a hold that ends inside a step
/// (h = 1e-4: 660.25 steps) puts the board's first instruction at an exact
/// cycle. At the end of step 661 the board has run 661 x 1600 - 1,056,398 =
/// 1202 cycles in both engines (classic floors its owed cycles); floating
/// point noise in the seconds (1202.00000000015) must not make it 1203.
#[test]
fn a_start_up_that_ends_mid_step_puts_the_first_instruction_at_a_whole_cycle() {
    let host = BoardHost::booting(hex_words(BLINK), 0.0);
    let h = 1e-4;
    let now = 661.0 * h;
    assert_eq!(host.cycle_at(now), 1202, "first cycle at or after step 661's end");
    assert_eq!(host.cycle_near(now), 1202);
    assert_eq!(host.cycle_by(now), 1202);
    // One step earlier the hold has not ended: nothing has run.
    assert_eq!(host.cycle_at(660.0 * h), 0);
    assert_eq!(host.cycle_by(660.0 * h), 0);
}

const BOOT_COUNT: &str = include_str!("../../../../test/sim/engine/__fixtures__/boot_count.hex");

/// EDGEIC6 (8c70bd4), board call op 11, `SimEngine.resetArduino`: a user
/// reset keeps the EEPROM (non-volatile) and the parts wired to the board's
/// pins and bus, as classic's `reset()` keeps its `eepromBackend` and its
/// pin and TWI targets. Before, the new machine came up with an erased
/// EEPROM and no parts. boot_count counts its boots in EEPROM byte 0.
#[test]
fn a_user_reset_keeps_the_eeprom_and_the_wired_parts() {
    use super::bmp280::Bmp280;
    use super::parts::I2cPart;
    let mut host = BoardHost::new(hex_words(BOOT_COUNT), 0.0);
    host.board.cpu.p.parts.i2c.push(I2cPart::Bmp280(Bmp280::new(0x77)));
    run_from(&mut host, 0.0, 0.3, &[]);
    assert_eq!(host.eeprom()[0], 1, "boot 1 counted");
    let mut out = Vec::new();
    assert!(host.call(0.3, 11, &[], &mut out).unwrap());
    let back = 0.3 + super::host::AVR_START_UP_S + 0.3;
    run_from(&mut host, 0.3, back, &[]);
    assert_eq!(host.eeprom()[0], 2, "the sketch booted again and found boot 1 kept");
    assert!(matches!(host.board.cpu.p.parts.i2c.as_slice(), [I2cPart::Bmp280(_)]), "the BMP280 is still on the bus");
}

/// SRAMKEEP: test/sim/engine/__fixtures__/sram_keep.ino, a boot counter
/// (`boots`, u16 at 0x1CA) and a magic word (`magic`, u32 at 0x1CC: avr-nm
/// of the build) in `.noinit`, which avr-libc's start-up neither copies nor
/// clears; each boot counts itself, starting afresh when the magic word is
/// missing, and a 'w' on the serial input raises a watchdog system reset.
const SRAM_KEEP: &str = include_str!("../../../../test/sim/engine/__fixtures__/sram_keep.hex");
const BOOTS: usize = 0x1ca;
const MAGIC: usize = 0x1cc;

/// The sketch's boot count as its `.noinit` words stand, 0 without the
/// magic word.
fn boots(host: &BoardHost) -> u16 {
    let d = &host.board.cpu.data;
    let magic = u32::from_le_bytes([d[MAGIC], d[MAGIC + 1], d[MAGIC + 2], d[MAGIC + 3]]);
    if magic == 0x5aa5_c33c { u16::from_le_bytes([d[BOOTS], d[BOOTS + 1]]) } else { 0 }
}

/// The sketch booted once by 0.2 s, `act` at 0.2 s (it may run the host to
/// 0.25 s), then the board run to a second boot's end: the count it reads.
fn sram_keep_after(act: impl FnOnce(&mut BoardHost)) -> u16 {
    let mut host = BoardHost::new(hex_words(SRAM_KEEP), 0.0);
    run_from(&mut host, 0.0, 0.2, &[]);
    assert_eq!(boots(&host), 1, "the first boot counted");
    act(&mut host);
    let end = 0.25 + super::host::AVR_START_UP_S + 0.1;
    run_from(&mut host, 0.25, end, &[]);
    boots(&host)
}

/// An outage from 0.2 s to 0.25 s with the supply at `volts`.
fn outage(host: &mut BoardHost, volts: f64) {
    host.set_adc_reference(volts, None);
    for k in 0..=5 {
        host.service(0.2 + f64::from(k) * 0.01, false, |_| false, |_| Some(0.0));
    }
    host.set_adc_reference(5.0, None);
}

/// SRAMKEEP: Atmel-42735B 15.1 p.72 "During reset, all I/O Registers are
/// set to their initial values": SRAM is not among them, and a reset that
/// keeps the supply (the host's reset, its button and upload causes, the
/// watchdog reset, RESET held low and released) and a brown-out (above VPOT:
/// MCUSR's flags survive it, 15.9.1 p.79) leave it as it stood. So the
/// second boot finds the magic word and counts 2.
fn host_reset(args: &'static [f64]) -> impl FnOnce(&mut BoardHost) {
    move |h: &mut BoardHost| {
        let mut out = Vec::new();
        assert!(h.call(0.2, 11, args, &mut out).unwrap());
    }
}

#[test]
fn sramkeep_the_host_reset_keeps_sram() {
    assert_eq!(sram_keep_after(host_reset(&[])), 2);
}

#[test]
fn sramkeep_the_button_with_no_bootloader_keeps_sram() {
    assert_eq!(sram_keep_after(host_reset(&[1.0])), 2);
}

#[test]
fn sramkeep_an_upload_with_no_bootloader_keeps_sram() {
    assert_eq!(sram_keep_after(host_reset(&[2.0])), 2);
}

#[test]
fn sramkeep_the_watchdog_reset_the_sketch_raises_keeps_sram() {
    let n = sram_keep_after(|h| {
        h.serial_input(0.2, b"w");
        run_from(h, 0.2, 0.25, &[]);
    });
    assert_eq!(n, 2);
}

#[test]
fn sramkeep_reset_held_low_and_released_keeps_sram() {
    let n = sram_keep_after(|h| {
        h.set_external_reset(true);
        for k in 0..=5 {
            h.service(0.2 + f64::from(k) * 0.01, true, |_| false, |_| Some(0.0));
        }
        h.set_external_reset(false);
    });
    assert_eq!(n, 2);
}

#[test]
fn sramkeep_a_brown_out_to_2_v_keeps_sram() {
    assert_eq!(sram_keep_after(|h| outage(h, 2.0)), 2);
}

/// SRAMKEEP: a supply lost to VPOT (1.0 V falling, Table 32-7 p.370) is a
/// power-on reset, after which SRAM holds what the datasheet does not give:
/// the core's data space starts zero-filled, so the magic word is gone and
/// the count starts over.
#[test]
fn sramkeep_a_power_on_reset_starts_the_count_over() {
    assert_eq!(sram_keep_after(|h| outage(h, 0.0)), 1);
}
