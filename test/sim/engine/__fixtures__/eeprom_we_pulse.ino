// Eight bytes into a 28C16 or 28C256 with digitalWrite(): A0-A2 on D10-D12,
// IO0-IO7 on D2-D9, /WE on D13 pulsed low for about 5 us per byte (two
// digitalWrite() calls around delayMicroseconds(1)), then 12 ms for the
// write cycle (the 28C256's tWC is 10 ms).
const int WE = 13;
const byte DATA[8] = {0x3C, 0xA5, 0x0F, 0xF0, 0x81, 0x7E, 0x55, 0xAA};

void setup() {
  digitalWrite(WE, HIGH);
  pinMode(WE, OUTPUT);
  for (int pin = 2; pin <= 12; pin++) pinMode(pin, OUTPUT);
  for (int addr = 0; addr < 8; addr++) {
    for (int bit = 0; bit < 3; bit++) digitalWrite(10 + bit, (addr >> bit) & 1);
    for (int bit = 0; bit < 8; bit++) digitalWrite(2 + bit, (DATA[addr] >> bit) & 1);
    digitalWrite(WE, LOW);
    delayMicroseconds(1);
    digitalWrite(WE, HIGH);
    delay(12);
  }
}

void loop() {}
