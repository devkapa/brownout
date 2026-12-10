// W4AVR-15 (P3b): a pin-change interrupt on D8 (PB0, PCINT0) with an empty loop; each change toggles D7.
volatile uint8_t n;
ISR(PCINT0_vect) {
  n++;
  digitalWrite(7, n & 1);
}
void setup() {
  pinMode(7, OUTPUT);
  pinMode(8, INPUT);
  PCMSK0 = _BV(PCINT0);
  PCICR = _BV(PCIE0);
}
void loop() {}
