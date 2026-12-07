// W4AVR-16 (0d): a busy loop (D3 echoed on D13) without an interrupt (no checkpoint).
volatile uint8_t n;
void isr() { n++; }
void setup() { pinMode(13, OUTPUT); pinMode(3, INPUT); }
void loop() { digitalWrite(13, digitalRead(3)); }
