//! The run-ahead board (`board.rs`) against plain instruction stepping: the
//! same program, inputs and cycles must give the same machine state and the
//! same edges whichever way it is advanced.

use super::board::{reads_pin_register, AvrBoard, Edge, Stop, starts_adc};
use super::gpio::PinState;
use super::harness::{state_record, STATE_WORDS};
use super::instr::avr_instruction;
use super::periph_tests::hex_words;

const BLINK: &str = include_str!("../../../../test/sim/engine/__fixtures__/blink.hex");
const CLOCK_HZ: f64 = 16e6;

fn record(board: &AvrBoard) -> Vec<f64> {
    let mut out = vec![0.0; STATE_WORDS];
    state_record(&board.cpu, &mut out);
    out
}

/// `ArduinoMcu.step`'s loop on a board: no stops, edges collected at the end.
fn step_plain(board: &mut AvrBoard, end: u64) {
    while board.cpu.cycles < end {
        avr_instruction(&mut board.cpu);
        board.cpu.tick();
    }
    board.collect_edges();
}

/// Runs to `end` stopping at every edge and read, as a host would.
fn run_ahead(board: &mut AvrBoard, end: u64) -> (u64, u64) {
    let (mut edges, mut reads) = (0, 0);
    loop {
        match board.advance(end, true) {
            Stop::Deadline => return (edges, reads),
            Stop::Edge => edges += 1,
            Stop::InputRead => reads += 1,
            Stop::AdcStart | Stop::Watch | Stop::Paused => {}
        }
    }
}

#[test]
fn blink_run_ahead_matches_plain_stepping_and_d13_is_a_steady_square_wave() {
    let mut plain = AvrBoard::new(hex_words(BLINK));
    let mut ahead = AvrBoard::new(hex_words(BLINK));
    // Plain in engine-sized steps of 100 us, as classic's MCU_H_MAX cap runs it.
    let step = (1e-4 * CLOCK_HZ) as u64;
    let end = (3.2 * CLOCK_HZ) as u64;
    let mut t = 0;
    while t < end {
        t += step;
        step_plain(&mut plain, t);
    }
    let (stops, reads) = run_ahead(&mut ahead, plain.cpu.cycles);
    assert_eq!(record(&plain), record(&ahead));
    let (pe, ae) = (plain.take_edges(), ahead.take_edges());
    assert_eq!(pe, ae);
    assert_eq!(reads, 0, "blink reads no pin");
    let d13: Vec<&Edge> = ae.iter().filter(|e| e.pin == 13).collect();
    assert!(stops as usize >= d13.len(), "one stop per edge-making write");
    // An output, then a steady square wave: every high-to-high period equal.
    assert_eq!(d13[0].state, PinState::Low, "pinMode(13, OUTPUT) drives it low first");
    let highs: Vec<u64> = d13.iter().filter(|e| e.state == PinState::High).map(|e| e.cycle).collect();
    assert!(highs.len() >= 2, "{d13:?}");
    let first = (highs[1] - highs[0]) as f64;
    for w in highs.windows(2) {
        let dt = (w[1] - w[0]) as f64;
        assert!((dt / first - 1.0).abs() < 1e-3, "period {} s vs {} s", dt / CLOCK_HZ, first / CLOCK_HZ);
    }
}

/// DDRB = 0xff; loop { PORTB = PIND } : a pin echo, D2 -> D10.
const ECHO: [u16; 5] = [0xEF1F, 0xB914, 0xB109, 0xB905, 0xCFFD];

#[test]
fn input_read_stops_before_the_instruction_that_reads_pind() {
    let mut b = AvrBoard::new(ECHO.to_vec());
    assert_eq!(b.advance(1_000, true), Stop::Edge, "DDRB write drives PB0-PB5 low");
    assert_eq!(b.advance(1_000, true), Stop::InputRead);
    assert!(reads_pin_register(&b.cpu));
    let pc = b.cpu.pc;
    b.set_input(2, true);
    assert_eq!(b.advance(1_000, true), Stop::Edge, "OUT PORTB drives D10 high");
    assert_eq!(b.cpu.pc, pc + 2);
    let e = b.take_edges();
    assert_eq!(e.last().map(|e| (e.pin, e.state)), Some((10, PinState::High)));
}

/// The same input changes, applied eagerly at their cycle (deadline stops)
/// or lazily at the reads that see them, leave the board in the same state
/// with the same edges.
#[test]
fn echo_lazy_inputs_match_eager_inputs() {
    let changes: Vec<(u64, bool)> = (1..40).map(|i| (i * 977 + (i * i) % 13, i % 2 == 1)).collect();
    let end = 45_000;
    let mut eager = AvrBoard::new(ECHO.to_vec());
    for &(at, level) in &changes {
        while eager.advance(at, false) != Stop::Deadline {}
        eager.set_input(2, level);
    }
    while eager.advance(end, false) != Stop::Deadline {}

    let mut lazy = AvrBoard::new(ECHO.to_vec());
    let level_at = |c: u64| changes.iter().rev().find(|(at, _)| *at <= c).map_or(false, |x| x.1);
    let mut reads = 0;
    loop {
        match lazy.advance(end, true) {
            Stop::Deadline => break,
            Stop::Edge | Stop::AdcStart | Stop::Watch | Stop::Paused => {}
            Stop::InputRead => {
                reads += 1;
                let c = lazy.cpu.cycles;
                lazy.set_input(2, level_at(c));
            }
        }
    }
    assert!(reads > 1000);
    assert_eq!(lazy.cpu.cycles, eager.cpu.cycles);
    assert_eq!(record(&lazy), record(&eager));
    let (le, ee) = (lazy.take_edges(), eager.take_edges());
    assert_eq!(le, ee);
    assert_eq!(le.iter().filter(|e| e.pin == 10).count(), 1 + changes.len(), "DDRB's low, then one per change");
}

/// Every PINx addressing form is caught, through the pointer registers too.
#[test]
fn reads_pin_register_decodes_every_addressing_form() {
    // in r16,PINB ; sbis PINC,3 ; lds r16,0x0029 ; ld r16,X ; ldd r16,Y+5 ; ld r16,-Z ; in r16,PORTB
    let prog = vec![0xB103, 0x9B33, 0x9100, 0x0029, 0x910C, 0x810D, 0x9102, 0xB105];
    let mut b = AvrBoard::new(prog);
    let at = |b: &mut AvrBoard, pc: i32| {
        b.cpu.pc = pc;
        reads_pin_register(&b.cpu)
    };
    assert!(at(&mut b, 0));
    assert!(at(&mut b, 1));
    assert!(at(&mut b, 2));
    b.cpu.set16(26, 0x26);
    assert!(at(&mut b, 4));
    b.cpu.set16(26, 0x25);
    assert!(!at(&mut b, 4));
    b.cpu.set16(28, 0x24);
    assert!(at(&mut b, 5));
    b.cpu.set16(30, 0x2a);
    assert!(at(&mut b, 6));
    assert!(!at(&mut b, 7));
}

/// POLL4 (release blocker 39): a conversion takes its channel's volts at
/// its sample-and-hold instant, where the board stops (`AdcStart`): 13.5 ADC
/// clocks after the start of a first conversion, 1.5 after a normal one's,
/// the start being the ADC clock's next rising edge after the ADSC write,
/// counted from ADEN's set (ATmega328P 7810D-AVR-01/15 section 23.4 p.209,
/// Table 23-1 p.210). The store itself no longer stops; the result lands
/// avr8js's 25 (13) ADC clocks after the write, as before.
#[test]
fn adc_start_stops_at_the_sample_and_hold_instant() {
    // ldi r17,0x87 ; sts ADCSRA,r17 ; ldi r16,0xC7 ; sts ADCSRA,r16 ; st Z,r16 ; rjmp .-2
    let prog = vec![0xE817, 0x9310, 0x007A, 0xEC07, 0x9300, 0x007A, 0x8300, 0xCFFF];
    let mut b = AvrBoard::new(prog);
    assert_eq!(b.advance(1_000_000, true), Stop::AdcStart, "the first conversion's sample");
    let adc = b.cpu.p.adc.as_ref().unwrap().clone();
    let s = adc.sample.expect("a conversion waits for its sample");
    // ADEN at cycle e, ADSC a few cycles later (within the same ADC clock):
    // the conversion starts at e + 128, the sample is 13.5 ADC clocks on.
    assert_eq!(s.at, adc.enabled_at + 128 + 27 * 128 / 2);
    assert!(b.cpu.cycles >= s.at && b.cpu.cycles < s.at + 4, "stops at the first boundary past it: {} vs {}", b.cpu.cycles, s.at);
    let write = s.done - 25 * 128;
    assert!(write >= adc.enabled_at && write < adc.enabled_at + 128, "the result lands 25 ADC clocks after the write, inside ADEN's first ADC clock");
    b.cpu.set_adc_channel(0, 2.5);
    assert_eq!(b.advance(s.done + 10, true), Stop::Deadline, "the sample is taken; nothing else stops");
    assert!(b.cpu.p.adc.as_ref().unwrap().sample.is_none());
    let v = b.cpu.data[0x78] as u32 | (b.cpu.data[0x79] as u32) << 8;
    assert_eq!(v, 512, "floor(1024 * 2.5 / 5)");
    b.cpu.pc = 6;
    b.cpu.set16(30, 0x7a);
    assert!(starts_adc(&b.cpu), "ST Z with Z = ADCSRA and ADSC set");
    b.cpu.data[16] = 0x87;
    assert!(!starts_adc(&b.cpu), "ADSC clear");
}

/// INTR3 (release blocker 35): INTFn latches the selected edge with EIMSK
/// clear (7810D 12.2.3, p.55), so the store to EICRA that selects an edge
/// starts the pin's watch (as an EIMSK store does), its levels read first,
/// and a detached pin whose ISC still selects an edge stays watched.
#[test]
fn an_eicra_store_selecting_an_edge_watches_int0_with_eimsk_clear() {
    // ldi r16,0x02 ; sts EICRA,r16 ; rjmp .-2
    let prog = vec![0xE002, 0x9300, 0x0069, 0xCFFF];
    let mut b = AvrBoard::new(prog);
    assert_eq!(b.interrupt_inputs() & (1 << 2), 0, "ISC0 = 00, EIMSK clear: unwatched");
    assert_eq!(b.advance(1_000, true), Stop::InputRead, "the store reads the inputs first");
    assert_eq!(b.cpu.pc, 1);
    assert_eq!(b.advance(1_000, true), Stop::Watch, "the store starts the watch");
    assert_eq!(b.cpu.data[0x3d] & 1, 0, "EIMSK still clear");
    assert_ne!(b.interrupt_inputs() & (1 << 2), 0, "FALLING selected: D2 watched");
}
