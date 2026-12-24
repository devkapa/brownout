// A 3x3 push-button matrix scanned with no wait between driving a column and reading the rows, as the common keypad
// libraries scan it. Rows on D8-D10 with pull-ups, columns on D2-D4. Prints the buttons held on each scan that changes.
const byte ROWS[3] = {8, 9, 10};
const byte COLS[3] = {2, 3, 4};

uint16_t last = 0xFFFF;

void setup() {
  Serial.begin(115200);
  for (byte r = 0; r < 3; r++) pinMode(ROWS[r], INPUT_PULLUP);
}

void loop() {
  uint16_t held = 0;
  for (byte c = 0; c < 3; c++) {
    pinMode(COLS[c], OUTPUT);
    digitalWrite(COLS[c], LOW);
    for (byte r = 0; r < 3; r++) if (digitalRead(ROWS[r]) == LOW) held |= 1u << (r * 3 + c);
    pinMode(COLS[c], INPUT);
  }
  if (held == last) return;
  last = held;
  Serial.print('[');
  for (byte i = 0; i < 9; i++) if (held & (1u << i)) Serial.print((char)('1' + i));
  Serial.println(']');
}
