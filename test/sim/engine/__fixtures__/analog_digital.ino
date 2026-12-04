// W4AVR-2 lock-step sketch: A0-A5 as digital pins, and pull-up enables that change no level.
// A1 follows A0 (pull-up input), A3 = !A2; A4 flips between INPUT and INPUT_PULLUP every 3 ms, A5 between
// INPUT_PULLUP and OUTPUT LOW every 7 ms; D2 (pull-up) is read into a checksum with A4 and A5.
volatile uint16_t sum;
unsigned long t4, t5;
bool up4, out5;
void setup() {
  pinMode(A0, INPUT_PULLUP); pinMode(A1, OUTPUT);
  pinMode(A2, INPUT); pinMode(A3, OUTPUT);
  pinMode(A4, INPUT); pinMode(A5, INPUT_PULLUP);
  pinMode(2, INPUT_PULLUP);
}
void loop() {
  digitalWrite(A1, digitalRead(A0));
  digitalWrite(A3, !digitalRead(A2));
  sum = sum * 31 + (digitalRead(A4) << 2) + (digitalRead(A5) << 1) + digitalRead(2);
  unsigned long now = millis();
  if (now - t4 >= 3) { t4 = now; up4 = !up4; pinMode(A4, up4 ? INPUT_PULLUP : INPUT); }
  if (now - t5 >= 7) { t5 = now; out5 = !out5; if (out5) { pinMode(A5, OUTPUT); digitalWrite(A5, LOW); } else pinMode(A5, INPUT_PULLUP); }
}
