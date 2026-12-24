// Reads a 74HC165 straight after each clock, as shiftIn() does: /PL on D8, CP on D9, Q7 on D10. Prints the seven bits
// that follow the first, most significant bit first.
void setup() {
  Serial.begin(115200);
  pinMode(8, OUTPUT);
  pinMode(9, OUTPUT);
  digitalWrite(9, LOW);
  digitalWrite(8, LOW);
  digitalWrite(8, HIGH);
  byte value = 0;
  for (byte i = 0; i < 7; i++) {
    digitalWrite(9, HIGH);
    value = value << 1 | digitalRead(10);
    digitalWrite(9, LOW);
  }
  Serial.println(value, HEX);
}

void loop() {}
