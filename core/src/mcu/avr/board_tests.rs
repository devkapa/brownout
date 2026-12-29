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
    // ADMUX 0: REFS 00, AREF (Atmel-42735B Table 28-3 p.316). AVCC1: AREF
    // wired at 5 V (the reference avr8js assumed); unwired it would be the
    // AREF capacitor, discharged from power-up.
    b.cpu.set_adc_reference(5.0, Some(5.0));
    assert_eq!(b.advance(s.done + 10, true), Stop::Deadline, "the sample is taken; nothing else stops");
    assert!(b.cpu.p.adc.as_ref().unwrap().sample.is_none());
    let v = b.cpu.data[0x78] as u32 | (b.cpu.data[0x79] as u32) << 8;
    assert_eq!(v, 512, "floor(1024 * 2.5 / 5) (section 28.7 p.315)");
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

/// UNOIDLE1: the image an empty hex gives a board (compile/boards.ts:
/// `parseIntelHex`'s zero-filled buffer cut to the record's 16384 words).
/// Word 0x0000 is NOP, so the machine runs NOPs from reset forever.
fn empty_flash() -> Vec<u16> {
    vec![0; crate::kinds::BOARD_FLASH_WORDS]
}

/// Instructions `advance` dispatched one by one while `f` runs.
fn steps_in(f: impl FnOnce()) -> u64 {
    let before = super::board::STEPS.with(|s| s.get());
    f();
    super::board::STEPS.with(|s| s.get()) - before
}

/// Runs to `end` in frames of `frame` cycles, stopping at edges as a host does.
fn run_frames(board: &mut AvrBoard, end: u64, frame: u64) {
    let mut t = board.cpu.cycles;
    while t < end {
        t = (t + frame).min(end);
        run_ahead(board, t);
    }
}

#[test]
fn unoidle1_an_empty_flash_board_runs_a_simulated_second_in_few_steps() {
    // The NOPs change nothing but PC and the cycle count, so a second costs
    // a bounded number of dispatches (one per flash wrap and per frame), not
    // one per cycle (16 million at 16 MHz). The bound is against a board
    // with a program: blink's second dispatches millions of instructions.
    let second = CLOCK_HZ as u64;
    let frame = second / 60;
    let mut empty = AvrBoard::new(empty_flash());
    let idle = steps_in(|| run_frames(&mut empty, second, frame));
    let mut blink = AvrBoard::new(hex_words(BLINK));
    let busy = steps_in(|| run_frames(&mut blink, second, frame));
    assert!(busy > 1_000_000, "blink dispatched {busy} instructions in a second");
    assert!(idle <= 4_000, "an empty flash dispatched {idle} instructions in a simulated second (blink: {busy})");
}

#[test]
fn unoidle1_an_empty_flash_board_ends_where_plain_nop_stepping_ends() {
    // Closed form: one NOP per cycle from PC 0, PC wrapping at the 16384-word
    // flash (avr8js `(pc + 1) % progMem.length`); the pins stay as reset
    // leaves them (inputs, no pull-up: DDRx = PORTx = 0, ATmega328P 7810D
    // section 14.2.1, Table 14-1) and the board makes no edge.
    let end = CLOCK_HZ as u64 + 12_345;
    let mut plain = AvrBoard::new(empty_flash());
    step_plain(&mut plain, end);
    let mut ahead = AvrBoard::new(empty_flash());
    run_frames(&mut ahead, end, (CLOCK_HZ / 60.0) as u64);
    assert_eq!(ahead.cpu.cycles, end);
    assert_eq!(ahead.cpu.pc as u64, end % crate::kinds::BOARD_FLASH_WORDS as u64);
    assert_eq!(record(&plain), record(&ahead));
    assert_eq!(plain.take_edges(), ahead.take_edges());
    assert!(ahead.take_edges().is_empty());
    for pin in 0..20 {
        assert_eq!(ahead.drive_state(pin), PinState::Input, "pin {pin}");
    }
}

/// UNOIDLE1: a NOP sled with a timer interrupt firing inside it. Reset jumps
/// to main at 0x40: TCCR0B = 1 (clk/1), TIMSK0 = TOIE0, DDRB5 = 1, SEI, then
/// 3000 NOPs and an RJMP back to the first. TIMER0_OVF (vector 0x20) toggles
/// PB5 (D13) through PINB and returns. Overflows every 256 cycles land
/// inside the sled.
fn nop_sled_with_timer_irq() -> Vec<u16> {
    let mut w = empty_flash();
    w[0] = 0xC03F; // rjmp 0x40
    w[0x20] = 0x9A1D; // sbi PINB, 5
    w[0x21] = 0x9518; // reti
    let main = [0xE001, 0xBD05, 0x9300, 0x006E, 0x9A25, 0x9478]; // ldi r16,1; out TCCR0B; sts TIMSK0; sbi DDRB,5; sei
    w[0x40..0x46].copy_from_slice(&main);
    let n = 3000;
    let back = -(n as i32 + 1);
    w[0x46 + n] = 0xC000 | (back as u16 & 0x0fff);
    w
}

#[test]
fn unoidle1_a_nop_sled_with_timer_interrupts_matches_plain_stepping() {
    let end = 2_000_000;
    let mut plain = AvrBoard::new(nop_sled_with_timer_irq());
    step_plain(&mut plain, end);
    let mut ahead = AvrBoard::new(nop_sled_with_timer_irq());
    run_frames(&mut ahead, plain.cpu.cycles, 7_919);
    assert_eq!(record(&plain), record(&ahead));
    let (pe, ae) = (plain.take_edges(), ahead.take_edges());
    assert!(ae.iter().filter(|e| e.pin == 13).count() > 1000, "the ISR toggles D13 every overflow: {} edges", ae.len());
    assert_eq!(pe, ae);
}

/// AVRCYC2: TIMER0_OVF pending (I clear) when SEI runs at the head of a NOP
/// sled. Reset jumps to 0x40: TCCR0B = 1 (clk/1), TIMSK0 = TOIE0, 400 NOPs
/// (TOV0 sets at the first overflow, 256 counts), SEI at 0x1d4, then NOPs to
/// the end of flash. The vector (0x20) spins on itself.
fn sei_into_a_nop_sled_with_an_interrupt_pending() -> Vec<u16> {
    let mut w = empty_flash();
    w[0] = 0xC03F; // rjmp 0x40
    w[0x20] = 0xCFFF; // rjmp .-2
    let main = [0xE001, 0xBD05, 0x9300, 0x006E]; // ldi r16,1; out TCCR0B; sts TIMSK0
    w[0x40..0x44].copy_from_slice(&main);
    w[0x1d4] = 0x9478; // sei
    w
}

#[test]
fn avrcyc2_a_nop_run_after_sei_takes_the_pending_interrupt_one_nop_in() {
    // DS40002198A section 5.104.1 p.124 / 7810D section 6.7 p.15: the
    // instruction after SEI (the first NOP, 0x1d5) runs before the pending
    // interrupt, which then pushes 0x1d6 (two bytes from the top of data
    // space, 7810D section 6.7.1 p.15). The run-ahead's NOP skipping must
    // stop there too, not run past it.
    let end = 4_000;
    let mut plain = AvrBoard::new(sei_into_a_nop_sled_with_an_interrupt_pending());
    step_plain(&mut plain, end);
    let mut ahead = AvrBoard::new(sei_into_a_nop_sled_with_an_interrupt_pending());
    run_frames(&mut ahead, plain.cpu.cycles, 997);
    for b in [&plain, &ahead] {
        let top = b.cpu.data.len() - 1;
        assert_eq!(b.cpu.pc, 0x20, "spinning in the handler");
        assert_eq!(b.cpu.sp() as usize, top - 2);
        assert_eq!((b.cpu.data[top - 1], b.cpu.data[top]), (0x01, 0xd6), "returns to the word after the NOP that follows SEI");
    }
    assert_eq!(record(&plain), record(&ahead));
}

/// AVCC1 (release blocker 61): the 1.1 V bandgap input (MUX 1110,
/// Atmel-42735B Table 28-4 p.317) read against AVCC (REFS 01, Table 28-3
/// p.316) waits for its sample-and-hold instant like a pin, and reads the
/// AVCC the board has there: floor(1.1 * 1024 / 4.5) = 250 (section 28.7
/// p.315; VBG 1.1 V typical, Table 32-7 p.370), not against 5.0 V (225).
#[test]
fn avcc1_a_bandgap_conversion_reads_against_the_avcc_at_its_sample() {
    // ldi r16,0x4E ; sts ADMUX,r16 ; ldi r17,0x87 ; sts ADCSRA,r17 ; ldi r16,0xC7 ; sts ADCSRA,r16 ; rjmp .-2
    let prog = vec![0xE40E, 0x9300, 0x007C, 0xE817, 0x9310, 0x007A, 0xEC07, 0x9300, 0x007A, 0xCFFF];
    let mut b = AvrBoard::new(prog);
    assert_eq!(b.advance(1_000_000, true), Stop::AdcStart, "the bandgap conversion stops at its sample");
    let s = b.cpu.p.adc.as_ref().unwrap().sample.expect("a conversion waits for its sample");
    b.cpu.p.adc.as_mut().unwrap().avcc = 4.5;
    assert_eq!(b.advance(s.done + 10, true), Stop::Deadline);
    let v = b.cpu.data[0x78] as u32 | (b.cpu.data[0x79] as u32) << 8;
    assert_eq!(v, (1.1f64 * 1024.0 / 4.5).floor() as u32);
    assert_eq!(v, 250);
}

/// AVCC1: an unwired AREF is the board's AREF capacitor, charged to VREF
/// while an internal reference is selected (Atmel-42735B section 28.5.2
/// p.311: the AREF pin is directly connected to the ADC; Table 28-3 p.316:
/// AVCC "with external capacitor at AREF pin") and holding that charge once
/// REFS 00 turns the internal reference off. A conversion against AVCC at
/// 4.0 V, then one against the unwired AREF: both read 2.5 V as
/// floor(2.5 * 1024 / 4.0) = 640 (avr8js's constant AREF of 5.0 read 512).
#[test]
fn avcc1_an_unwired_aref_holds_the_reference_its_capacitor_was_charged_to() {
    // ldi r16,0x40 ; sts ADMUX,r16 ; ldi r17,0x87 ; sts ADCSRA,r17 ; ldi r16,0xC7 ; sts ADCSRA,r16
    // 1: lds r18,ADCSRA ; sbrc r18,6 ; rjmp 1b
    // ldi r16,0x00 ; sts ADMUX,r16 ; ldi r16,0xC7 ; sts ADCSRA,r16 ; rjmp .-2
    let prog = vec![
        0xE400, 0x9300, 0x007C, 0xE817, 0x9310, 0x007A, 0xEC07, 0x9300, 0x007A, 0x9120, 0x007A, 0xFD26, 0xCFFC, 0xE000, 0x9300, 0x007C, 0xEC07, 0x9300, 0x007A, 0xCFFF,
    ];
    let mut b = AvrBoard::new(prog);
    let result = |b: &AvrBoard| b.cpu.data[0x78] as u32 | (b.cpu.data[0x79] as u32) << 8;
    assert_eq!(b.advance(10_000_000, true), Stop::AdcStart, "the AVCC conversion's sample");
    b.cpu.set_adc_channel(0, 2.5);
    b.cpu.p.adc.as_mut().unwrap().avcc = 4.0;
    assert_eq!(b.advance(10_000_000, true), Stop::AdcStart, "the AREF conversion's sample");
    assert_eq!(result(&b), 640, "floor(2.5 * 1024 / 4.0) against AVCC");
    let s = b.cpu.p.adc.as_ref().unwrap().sample.unwrap();
    assert_eq!(b.advance(s.done + 10, true), Stop::Deadline);
    assert_eq!(result(&b), 640, "the unwired AREF holds the 4.0 V its capacitor took");
}
