// INTR2 (release blocker 34): intr_attach.ino's attach with no output edge just before it. Straps as intr_attach.ino:
// D5 D4 give the mode (both open RISING, D4 grounded FALLING, D5 grounded CHANGE, both grounded LOW), D6 grounded
// picks D3 over D2; tone(7, 500) runs from the start of setup. The attach comes 5 ms into setup.
// - D8 open: D12 rises just AFTER the attach (two cycles after the EIMSK store, or after the interrupt it lets in), so
//   nothing between the board's last levels and the store refreshes them (INTR1 found the first interrupt wrong here).
// - D8 grounded: D12 rises, 100 us later the sketch reads the pin (digitalRead: the board takes its levels there) and
//   attaches at once, so the store starts the watch with no output edge near it.
// Each interrupt toggles D13.
volatile uint16_t n;
void isr() {
  n++;
  PINB = _BV(5);
}
void setup() {
  pinMode(13, OUTPUT);
  pinMode(12, OUTPUT);
  pinMode(4, INPUT_PULLUP);
  pinMode(5, INPUT_PULLUP);
  pinMode(6, INPUT_PULLUP);
  pinMode(8, INPUT_PULLUP);
  tone(7, 500);
  delay(2);
  uint8_t mode = (digitalRead(4) ? 1 : 0) | (digitalRead(5) ? 2 : 0);
  uint8_t pin = digitalRead(6) ? 2 : 3;
  bool wait = !digitalRead(8);
  delay(3);
  if (wait) {
    PORTB |= _BV(4);
    delayMicroseconds(100);
    n = digitalRead(pin);
  }
  attachInterrupt(digitalPinToInterrupt(pin), isr, mode);
  PORTB |= _BV(4);
}
void loop() {}
