// POLL1 (release blocker 39): what a board reads by polling an input that moves between the circuit's events.
// The mode is strapped on D4/D5/D6 (INPUT_PULLUP, grounded = 0): mode = !D4 + 2 * !D5 + 4 * !D6.
// D12 rises just before the measurement (its edge marks the start in the trace); nothing else is driven during it.
// D2 is held low throughout (the release-blocker circuit ties it to D8 through 100k).
//  0: digitalRead(8) level changes in 20 ms of micros()      -> "E n"
//  1: PINB bit 0 (D8) changes in a tight loop, 20 ms           -> "E n"
//  2: pulseIn(8, HIGH) six times, interrupts off               -> "H w1 .. w6" (us)
//  3: pulseIn(8, LOW) six times, interrupts off                -> "L w1 .. w6" (us)
// (timer 0's overflow vector would stop pulseIn's count for its length when it lands inside a pulse.)
//  4: analogRead(A0) 32 times, each with micros() since D12    -> "A t v" per read
void setup() {
  Serial.begin(115200);
  pinMode(4, INPUT_PULLUP);
  pinMode(5, INPUT_PULLUP);
  pinMode(6, INPUT_PULLUP);
  pinMode(8, INPUT);
  pinMode(12, OUTPUT);
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW);
  delay(2);
  uint8_t mode = !digitalRead(4) + 2 * !digitalRead(5) + 4 * !digitalRead(6);
  digitalWrite(12, HIGH);
  unsigned long m0 = micros();
  if (mode <= 1) {
    unsigned int changes = 0;
    uint8_t last = mode ? (PINB & 1) : digitalRead(8);
    if (mode) {
      while (micros() - m0 < 20000) {
        uint8_t now = PINB & 1;
        if (now != last) { changes++; last = now; }
      }
    } else {
      while (micros() - m0 < 20000) {
        uint8_t now = digitalRead(8);
        if (now != last) { changes++; last = now; }
      }
    }
    Serial.print("E ");
    Serial.println(changes);
  } else if (mode <= 3) {
    unsigned long w[6];
    noInterrupts();
    for (uint8_t i = 0; i < 6; i++) w[i] = pulseIn(8, mode == 2 ? HIGH : LOW, 100000UL);
    interrupts();
    Serial.print(mode == 2 ? "H" : "L");
    for (uint8_t i = 0; i < 6; i++) { Serial.print(' '); Serial.print(w[i]); }
    Serial.println();
  } else {
    unsigned long t[32];
    int v[32];
    for (uint8_t i = 0; i < 32; i++) { t[i] = micros() - m0; v[i] = analogRead(A0); }
    for (uint8_t i = 0; i < 32; i++) { Serial.print("A "); Serial.print(t[i]); Serial.print(' '); Serial.println(v[i]); }
  }
}
void loop() {}
