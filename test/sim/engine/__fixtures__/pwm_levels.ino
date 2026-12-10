// W4AVR-21: analogWrite on every PWM pin: timer2 phase-correct (d3 OC2B, d11 OC2A), timer0 fast (d5 OC0B,
// d6 OC0A), timer1 8-bit phase-correct (d9 OC1A, d10 OC1B). 0 and 255 are digitalWrite LOW/HIGH (steady).
void setup() {
  analogWrite(3, 64);
  analogWrite(5, 128);
  analogWrite(6, 0);
  analogWrite(9, 192);
  analogWrite(10, 255);
  analogWrite(11, 32);
}
void loop() {}
