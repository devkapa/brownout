// INTR1 (release blocker 28b): attachInterrupt's first interrupt, on D2 (INT0) or D3 (INT1), in every mode.
// Straps, INPUT_PULLUP, read 2 ms into setup (classic's MCU runs its first step before any input is set): D4 and D5
// give the ISC value as the Arduino core's mode constants do (D5 D4: both open 3 RISING, D4 grounded 2 FALLING, D5
// grounded 1 CHANGE, both grounded 0 LOW), D6 grounded picks D3 over D2. tone(7, 500) runs from the start of setup,
// a square another pin of the same board can feed the interrupt pin, with edges before the attach. The attach comes
// 5 ms into setup, after the input has passed an edge; D12 goes high just before it (a low level held at the attach
// interrupts at once and leaves the main program one instruction between interrupts). Each interrupt toggles D13.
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
  tone(7, 500);
  delay(2);
  uint8_t mode = (digitalRead(4) ? 1 : 0) | (digitalRead(5) ? 2 : 0);
  uint8_t pin = digitalRead(6) ? 2 : 3;
  delay(3);
  PORTB |= _BV(4);
  attachInterrupt(digitalPinToInterrupt(pin), isr, mode);
}
void loop() {}
