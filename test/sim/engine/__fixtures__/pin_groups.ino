// Drives on several groups of wiring at once. What each line prints is in mcu-pin-sync.test.ts.
volatile unsigned rising;
ISR(INT0_vect) { rising++; }

unsigned ticksUntilHigh(byte mask) {
  TCNT1 = 0;
  while (!(PIND & mask) && TCNT1 < 60000) {}
  return TCNT1;
}

void setup() {
  Serial.begin(115200);
  delay(3);
  TCCR1A = 0; TCCR1B = 1;

  // D7 charges D2 in 262 us, and D9 toggles as D2 reads high: a filtered line of its own that nothing reads. Counts the
  // rising edges of ten charges, and those in which D2 read low again.
  DDRD |= _BV(7);
  DDRB |= _BV(1);
  EICRA = 3; EIFR = 1; EIMSK = 1;
  byte fell = 0;
  unsigned least = 65535, most = 0;
  for (byte i = 0; i < 10; i++) {
    PORTD |= _BV(7);
    unsigned t = ticksUntilHigh(_BV(2));
    PORTB ^= _BV(1);
    least = min(least, t); most = max(most, t);
    byte low = 0;
    for (byte k = 0; k < 100; k++) { if (!(PIND & _BV(2))) low = 1; delayMicroseconds(2); }
    fell += low;
    PORTD &= ~_BV(7);
    delayMicroseconds(3070);
  }
  EIMSK = 0;
  Serial.print("group ");
  Serial.print(rising); Serial.print(' '); Serial.print(fell); Serial.print(' ');
  Serial.print(least); Serial.print(' '); Serial.println(most);

  // D5 charges D6 in 183 us. Timed, then D6 is an output for 6 ms of toggles, then timed again.
  DDRD |= _BV(5);
  PORTD |= _BV(5);
  unsigned first = ticksUntilHigh(_BV(6));
  DDRD |= _BV(6);
  for (unsigned n = 0; n < 1500; n++) { PIND = _BV(6); delayMicroseconds(4); }
  PORTD &= ~(_BV(5) | _BV(6));
  delayMicroseconds(50);
  DDRD &= ~_BV(6);
  PORTD |= _BV(5);
  unsigned second = ticksUntilHigh(_BV(6));
  Serial.print("again ");
  Serial.print(first); Serial.print(' '); Serial.println(second);

  // D12 clocks a counter, read on A1-A4 at each clock, then D3 is read on D4 through a jumper, both ways.
  DDRB |= _BV(4);
  DDRD |= _BV(3);
  byte wrong = 0, levels = 0;
  for (byte n = 0; n < 40; n++) {
    for (byte k = 0; k < 8; k++) {
      PORTB |= _BV(4); asm volatile("nop\n nop\n nop\n nop"); levels ^= PINC;
      PORTB &= ~_BV(4); asm volatile("nop\n nop"); levels ^= PINC;
    }
    PORTD |= _BV(3); asm volatile("nop\n nop"); if (!(PIND & _BV(4))) wrong++;
    PORTD &= ~_BV(3); asm volatile("nop\n nop"); if (PIND & _BV(4)) wrong++;
    delayMicroseconds(100);
  }
  Serial.print("jumper ");
  Serial.println(wrong);

  // 205 clocks a microsecond apart, more than are solved one by one, and the count 3 ms later. The 320 above left it at 0.
  Serial.print("burst");
  for (byte n = 0; n < 4; n++) {
    for (byte i = 0; i < 205; i++) {
      PORTB |= _BV(4); delayMicroseconds(1);
      PORTB &= ~_BV(4); delayMicroseconds(1);
    }
    levels ^= PINC;
    delay(3);
    Serial.print(' '); Serial.print((PINC >> 1) & 15);
  }
  Serial.println();
  Serial.println(levels == 255 ? "done." : "done");
}

void loop() {}
