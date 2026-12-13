// BCD 0-9 on D4 (A) .. D7 (D) into a CD4511, its latch enable on D8: the sketch writes a new digit with LE low (the
// display follows), then latches it (LE high) and writes a different digit the display must not show.
void setup() {
  for (int p = 4; p <= 8; p++) pinMode(p, OUTPUT);
  digitalWrite(8, LOW);
}

static void bcd(int v) {
  for (int b = 0; b < 4; b++) digitalWrite(4 + b, (v >> b) & 1);
}

void loop() {
  for (int d = 0; d < 10; d++) {
    bcd(d);
    delay(43);
    digitalWrite(8, HIGH);
    bcd(9 - d);
    delay(29);
    digitalWrite(8, LOW);
  }
}
