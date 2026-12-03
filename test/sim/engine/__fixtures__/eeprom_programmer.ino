// An EEPROM programmer in the classic breadboard-computer layout: two
// cascaded 74HC595s hold the address (shiftOut() on D2 SER and D3 SRCLK,
// D4 RCLK; the far chip's QH drives the EEPROM's /OE), D5-D12 carry IO0-IO7
// and D13 is /WE. It writes the seven-segment decimal-digit image (common
// cathode, bit 0 = segment a) at addresses 0-15, 0x100-0x10F and
// 0x7F0-0x7FF, then leaves the address on 0x2A5 with /OE high.
const int SHIFT_DATA = 2;
const int SHIFT_CLK = 3;
const int SHIFT_LATCH = 4;
const int EEPROM_D0 = 5;
const int EEPROM_D7 = 12;
const int WRITE_EN = 13;

const byte DIGITS[16] = {0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07,
                         0x7f, 0x6f, 0x77, 0x7c, 0x39, 0x5e, 0x79, 0x71};

void setAddress(int address, bool outputEnable) {
  shiftOut(SHIFT_DATA, SHIFT_CLK, MSBFIRST, (address >> 8) | (outputEnable ? 0x00 : 0x80));
  shiftOut(SHIFT_DATA, SHIFT_CLK, MSBFIRST, address);
  digitalWrite(SHIFT_LATCH, LOW);
  digitalWrite(SHIFT_LATCH, HIGH);
  digitalWrite(SHIFT_LATCH, LOW);
}

void writeEEPROM(int address, byte data) {
  setAddress(address, false);
  for (int pin = EEPROM_D0; pin <= EEPROM_D7; pin++) pinMode(pin, OUTPUT);
  for (int pin = EEPROM_D0; pin <= EEPROM_D7; pin++) {
    digitalWrite(pin, data & 1);
    data = data >> 1;
  }
  digitalWrite(WRITE_EN, LOW);
  delayMicroseconds(1);
  digitalWrite(WRITE_EN, HIGH);
  delay(10);
}

void setup() {
  pinMode(SHIFT_DATA, OUTPUT);
  pinMode(SHIFT_CLK, OUTPUT);
  pinMode(SHIFT_LATCH, OUTPUT);
  digitalWrite(WRITE_EN, HIGH);
  pinMode(WRITE_EN, OUTPUT);
  for (int i = 0; i < 16; i++) writeEEPROM(i, DIGITS[i]);
  for (int i = 0; i < 16; i++) writeEEPROM(0x100 + i, DIGITS[15 - i]);
  for (int i = 0; i < 16; i++) writeEEPROM(0x7f0 + i, DIGITS[i] | 0x80);
  setAddress(0x2a5, false);
}

void loop() {}
