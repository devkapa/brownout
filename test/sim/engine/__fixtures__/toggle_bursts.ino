// D5 toggles without a wait. With D2 low it reads D6 after each 2000 toggles; with D2 high it never reads.
void setup() {
  DDRD = _BV(5);
  PORTD = _BV(2);
  delay(1);
  if (PIND & _BV(2)) {
    for (;;) PIND |= _BV(5);
  }
  volatile byte level;
  for (;;) {
    for (unsigned i = 0; i < 2000; i++) PIND = _BV(5);
    level = PIND;
  }
}

void loop() {}
