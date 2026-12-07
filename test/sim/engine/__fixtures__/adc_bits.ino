// W4AVR-15 (P3b): analogRead(A0) shown as 10 bits, D2-D7 the low six (PORTD 2-7) and D8-D11 the high four
// (PORTB 0-3), then held 1 ms, so a reader can decode each sample from the pin levels.
void setup() {
  DDRD |= 0xFC;
  DDRB |= 0x0F;
}
void loop() {
  uint16_t v = analogRead(A0);
  PORTD = (PORTD & 0x03) | ((v & 0x3F) << 2);
  PORTB = (PORTB & 0xF0) | ((v >> 6) & 0x0F);
  delay(1);
}
