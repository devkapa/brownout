// W4AVR-15 (P3b): attachInterrupt on D2 with an empty loop, so the only way the program sees D2 is the interrupt.
// D4/D5 (INPUT_PULLUP) pick the mode at setup: both open RISING, D5 grounded FALLING, D4 grounded CHANGE. The straps
// are read 2 ms into setup: classic's MCU runs its first step before any input is set, so it would read them LOW.
// Each interrupt counts; D13 shows bit 0 of the count and D12 bit 1.
volatile uint8_t n;
void isr() {
  n++;
  digitalWrite(13, n & 1);
  digitalWrite(12, (n >> 1) & 1);
}
void setup() {
  pinMode(13, OUTPUT);
  pinMode(12, OUTPUT);
  pinMode(4, INPUT_PULLUP);
  pinMode(5, INPUT_PULLUP);
  delay(2);
  uint8_t m = (digitalRead(4) ? 1 : 0) | (digitalRead(5) ? 2 : 0);
  attachInterrupt(digitalPinToInterrupt(2), isr, m == 3 ? RISING : m == 1 ? FALLING : CHANGE);
}
void loop() {}
