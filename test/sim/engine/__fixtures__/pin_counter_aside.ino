// A counter clocked and read while another line is toggled and read all the time. What each line prints is in
// mcu-pin-sync.test.ts. D7 charges D2 through an RC, D12 clocks a counter whose outputs are on A1-A4.
volatile unsigned changes;
ISR(PCINT1_vect) { changes++; }

byte sent;

void clockCounter(byte n) {
  for (byte i = 0; i < n; i++) {
    PORTB |= _BV(4); delayMicroseconds(1);
    PORTB &= ~_BV(4); delayMicroseconds(1);
  }
  sent += n;
}

byte count() { return (PINC >> 1) & 15; }

/** Toggles D7 and reads D2 for `us` microseconds. */
void keepLooking(unsigned long us) {
  static byte n;
  for (unsigned long start = micros(); micros() - start < us;) {
    if (n++ == 0) PIND = _BV(7);
    (void)PIND;
  }
}

void setup() {
  Serial.begin(115200);
  DDRD |= _BV(7);
  DDRB |= _BV(4);
  TCCR1A = 0; TCCR1B = 1;
  delay(3);

  // 203 clocks, and one more, then D2 and the counter one after the other: how many of eight counts are wrong.
  byte wrong = 0;
  for (byte k = 0; k < 8; k++) {
    clockCounter(203);
    keepLooking(2500);
    clockCounter(1);
    (void)PIND;
    if (count() != (sent & 15)) wrong++;
  }
  Serial.print("aside "); Serial.println(wrong);

  // The counter clocked every 3.3 ms and read every 66 ms, 1.2 ms after a clock.
  wrong = 0;
  for (byte k = 0; k < 4; k++) {
    for (byte i = 0; i < 20; i++) { keepLooking(3300); clockCounter(1); }
    keepLooking(1200);
    if (count() != (sent & 15)) wrong++;
  }
  Serial.print("rarely "); Serial.println(wrong);

  // Sixteen clocks nobody reads, 1.3 ms apart, are 16 changes of its first output (only that one interrupts).
  keepLooking(60000);
  PCMSK1 = _BV(1); PCIFR = 7; PCICR = 2;
  changes = 0;
  for (byte i = 0; i < 16; i++) { clockCounter(1); keepLooking(1300); }
  delay(2);
  PCICR = 0;
  Serial.print("edges "); Serial.println(changes);

  // A charge of D2, 262 us, with the counter clocked past what is solved just before and read in the middle of it.
  unsigned least = 65535, most = 0;
  for (byte i = 0; i < 8; i++) {
    PORTD &= ~_BV(7);
    delayMicroseconds(3070);
    clockCounter(203);
    noInterrupts();
    PORTD |= _BV(7);
    TCNT1 = 0;
    while (TCNT1 < 2000) {}
    clockCounter(1);
    (void)PINC;
    while (!(PIND & _BV(2)) && TCNT1 < 60000) {}
    unsigned t = TCNT1;
    interrupts();
    least = min(least, t); most = max(most, t);
  }
  Serial.print("charge "); Serial.print(least); Serial.print(' '); Serial.println(most);
  Serial.println("done");
}

void loop() {}
