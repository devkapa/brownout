// W4AVR-16 (0d): a busy loop (D3 echoed on D13) with INT0 on D2 attached, so every run-ahead checkpoints.
volatile uint8_t n;
void isr() { n++; }
void setup() { pinMode(13, OUTPUT); pinMode(3, INPUT); attachInterrupt(digitalPinToInterrupt(2), isr, CHANGE); }
void loop() { digitalWrite(13, digitalRead(3)); }
