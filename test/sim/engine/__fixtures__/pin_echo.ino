// W4AVR-1 lock-step sketch: digitalRead and digitalWrite in one loop, plus a millis()-timed square wave.
// D13 follows D2, D12 = D3 xor D4, D11 toggles every 5 ms; D5-D9 are read into a checksum.
volatile uint16_t sum;
unsigned long last;
void setup() {
  pinMode(13, OUTPUT); pinMode(12, OUTPUT); pinMode(11, OUTPUT);
  pinMode(10, INPUT_PULLUP);
}
void loop() {
  digitalWrite(13, digitalRead(2));
  digitalWrite(12, digitalRead(3) ^ digitalRead(4));
  uint8_t b = 0;
  for (int p = 5; p <= 10; p++) b = (b << 1) | digitalRead(p);
  sum = sum * 31 + b;
  unsigned long now = millis();
  if (now - last >= 5) { last = now; digitalWrite(11, !digitalRead(11)); }
}
