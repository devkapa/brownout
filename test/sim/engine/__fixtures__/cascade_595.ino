// Three bytes into a chain of 74HC595s with shiftOut() (SER D11, SRCLK D12,
// RCLK D8), then one latch pulse. With two chips the near chip holds 0xE1 and
// the far chip 0x5C; a third chip holds 0xB2.
const int SER = 11;
const int SRCLK = 12;
const int RCLK = 8;

void setup() {
  pinMode(SER, OUTPUT);
  pinMode(SRCLK, OUTPUT);
  pinMode(RCLK, OUTPUT);
  digitalWrite(RCLK, LOW);
  shiftOut(SER, SRCLK, MSBFIRST, 0xB2);
  shiftOut(SER, SRCLK, MSBFIRST, 0x5C);
  shiftOut(SER, SRCLK, MSBFIRST, 0xE1);
  digitalWrite(RCLK, HIGH);
  digitalWrite(RCLK, LOW);
}

void loop() {}
