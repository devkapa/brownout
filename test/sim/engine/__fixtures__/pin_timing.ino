// Drives whose timing is read later. What each line prints is in mcu-pin-sync.test.ts. D12 reaches D6 through 100k, with
// 10 nF from D6 to ground: 1 ms.
unsigned ticksUntil(byte mask, byte level) {
  noInterrupts();
  TCNT1 = 0;
  while ((PIND & mask) != level && TCNT1 < 60000) {}
  unsigned t = TCNT1;
  interrupts();
  return t;
}

void setup() {
  // A charge that has run for 300 us before the first look at it, in 62.5 ns ticks. The test stops the board in the wait.
  DDRB |= _BV(4);
  TCCR1A = 0; TCCR1B = 1;
  PORTB |= _BV(4);
  delayMicroseconds(300);
  unsigned t = ticksUntil(_BV(6), _BV(6));
  Serial.begin(115200);
  Serial.print("wait ");
  Serial.println(t);

  // An RC-time sensor on one pin: D6 charges the capacitor for 1 ms, lets go and times the fall through the 100k.
  PORTB &= ~_BV(4);
  unsigned least = 65535, most = 0;
  for (byte i = 0; i < 5; i++) {
    PORTD |= _BV(6); DDRD |= _BV(6);
    delayMicroseconds(1000);
    DDRD &= ~_BV(6); PORTD &= ~_BV(6);
    t = ticksUntil(_BV(6), 0);
    least = min(least, t); most = max(most, t);
    delay(60);
  }
  Serial.print("fall ");
  Serial.print(least); Serial.print(' '); Serial.println(most);

  // Forty clocks of a counter on D5, a microsecond apart, then its outputs on D8-D11 at once and 2 ms later.
  pinMode(5, OUTPUT);
  byte now[6], later[6];
  for (byte k = 0; k < 6; k++) {
    for (byte i = 0; i < 40; i++) {
      PORTD |= _BV(5); delayMicroseconds(1);
      PORTD &= ~_BV(5); delayMicroseconds(1);
    }
    now[k] = PINB & 15;
    delay(2);
    later[k] = PINB & 15;
  }
  Serial.print("count");
  for (byte k = 0; k < 6; k++) { Serial.print(' '); Serial.print(now[k]); Serial.print(' '); Serial.print(later[k]); }
  Serial.println();
  Serial.println("done");
}

void loop() {}
