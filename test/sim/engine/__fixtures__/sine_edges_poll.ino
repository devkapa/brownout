// UNJUDGED2 probe, a POLL2 test fixture (test/core/poll-read.test.ts, arduino-cli 1.4.1, arduino:avr 1.8.7, --fqbn arduino:avr:uno): counts the level changes a board reads on D8 in
// 20 ms of its own clock, polling PINB0 (D8) in a tight loop, well under a microsecond a look. D2 is held low: it
// reaches D8 through 100k, a 1 kHz sine through 1k.
void setup() {
  Serial.begin(115200);
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW);
  pinMode(8, INPUT);
  delay(2);
  unsigned int changes = 0;
  uint8_t last = PINB & 1;
  unsigned long start = micros();
  while (micros() - start < 20000) {
    uint8_t now = PINB & 1;
    if (now != last) { changes++; last = now; }
  }
  Serial.print("E ");
  Serial.println(changes);
}
void loop() {}
