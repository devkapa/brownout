// UNJUDGED2 (mcu-pin-sync, a waveform on wiring the program drives): as matrix_scan_no_delay.ino scans, D2 goes
// between driving low and letting go (DDRD bit 2, PORTD2 low) around each look at D8 (INPUT_PULLUP, PINB0). Counts
// the level changes those looks see in 20 ms of the board's own clock and prints them once. A 1 kHz sine reaches D8
// through 1k, D2 through 100k.
void setup() {
  Serial.begin(115200);
  pinMode(8, INPUT_PULLUP);
  pinMode(2, INPUT);
  digitalWrite(2, LOW);
  delay(2);
  unsigned int changes = 0;
  uint8_t last = PINB & 1;
  unsigned long start = micros();
  while (micros() - start < 20000) {
    DDRD |= _BV(2);
    uint8_t now = PINB & 1;
    DDRD &= ~_BV(2);
    if (now != last) { changes++; last = now; }
  }
  Serial.print("E ");
  Serial.println(changes);
}
void loop() {}
