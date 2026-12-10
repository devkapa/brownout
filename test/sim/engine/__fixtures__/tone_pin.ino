// W4AVR-21: tone() at 1 kHz on d8 (timer2 CTC, the compare ISR toggles the pin).
void setup() { tone(8, 1000); }
void loop() {}
