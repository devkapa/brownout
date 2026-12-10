// A CD4017 clocked by D9 with short pulses, reset on D10 every seven clocks, Q0-Q4 on LEDs.
void setup() {
  pinMode(9, OUTPUT);
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);
  delayMicroseconds(330);
  digitalWrite(10, LOW);
}

void loop() {
  for (int i = 0; i < 7; i++) {
    delay(31);
    digitalWrite(9, HIGH);
    digitalWrite(9, LOW);
  }
  delayMicroseconds(2370);
  digitalWrite(10, HIGH);
  digitalWrite(10, LOW);
}
