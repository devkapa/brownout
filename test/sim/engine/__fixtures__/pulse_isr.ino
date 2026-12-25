// AVRCYC4 (blocker 54, item 2): pulseIn with timer 0's overflow interrupt left on, on pulses whose phase against
// timer 0 is fixed by construction. Timer 1 (CTC, /8, OCR1A 5631) toggles OC1A (D9) every 45056 cycles, 2.75 of
// timer 0's overflows (16384 cycles at /64); D9 is wired to D8. Both timers are stopped and started back to back with
// interrupts off, timer 0 from 0 and timer 1 from 2303, so D9's edges fall at 1.625 + 2.75 i overflows after the
// start (half i is HIGH for even i), every edge at least 2048 cycles from an overflow. The start comes before
// timer 0's first overflow since init(), so timer0_fract is 0 there and the ISR's fract path (timer0_fract + 3
// reaching 125) is first taken at overflow 42.
// Measured: the LOW halves 1, 3, 5, 7, 9 and 11 (overflows 5-7, 10-12, ..., 32-34: three each, none the fract path),
// then the HIGH half 14 (overflows 41 and 42: two, the second the fract path). pulseIn(8, HIGH) is called as half 12
// starts, so it waits half 12 out and times half 14. The readings are printed once all are taken (a UART interrupt
// inside a pulse would steal cycles too).
unsigned long w[7];

void setup() {
  pinMode(9, OUTPUT);
  pinMode(8, INPUT);
  cli();
  TCCR0B = 0;
  TCCR1B = 0;
  TCNT0 = 0;
  TCCR1A = _BV(COM1A0);
  OCR1A = 5631;
  TCNT1 = 2303;
  TIFR0 = 0xff;
  TIFR1 = 0xff;
  TCCR1B = _BV(WGM12) | _BV(CS11);
  TCCR0B = _BV(CS01) | _BV(CS00);
  sei();
  for (uint8_t i = 0; i < 6; i++) w[i] = pulseIn(8, LOW);
  w[6] = pulseIn(8, HIGH);
  Serial.begin(115200);
  Serial.print("W");
  for (uint8_t i = 0; i < 7; i++) {
    Serial.print(' ');
    Serial.print(w[i]);
  }
  Serial.println();
}

void loop() {}
