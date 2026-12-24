// An HC-SR04 on D3 (TRIG) and D4 (ECHO), timed with pulseIn. Prints each echo's width in us.
void setup() {
  Serial.begin(115200);
  pinMode(3, OUTPUT);
  for (byte i = 0; i < 5; i++) {
    digitalWrite(3, HIGH);
    delayMicroseconds(10);
    digitalWrite(3, LOW);
    Serial.println(pulseIn(4, HIGH, 25000));
    delay(5);
  }
  Serial.println("done");
}

void loop() {}
