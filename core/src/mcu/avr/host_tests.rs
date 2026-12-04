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

#[test]
fn a_power_outage_delays_everything_after_it_by_its_length() {
    let (off, on) = (1.2, 1.7);
    let mut host = BoardHost::new(hex_words(BLINK), 0.0);
    let got = run(&mut host, 4.0, 13, |t| !(off..on).contains(&t), |_, _| false, &[off, on]);
    let want: Vec<_> = plain_edges(BLINK, 4.0, 13)
        .into_iter()
        .map(|(t, s)| (if t > off { t + (on - off) } else { t }, s))
        .filter(|(t, _)| *t <= 4.0)
        .collect();
    assert_eq!(got.len(), want.len());
    for (g, w) in got.iter().zip(&want) {
        assert_eq!(g.1, w.1);
        assert!((g.0 - w.0).abs() < 1e-12, "{g:?} vs {w:?}");
    }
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
