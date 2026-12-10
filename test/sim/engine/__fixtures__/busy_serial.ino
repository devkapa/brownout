// W4AVR-28: busy_noint's loop (D3 echoed on D13) with Serial.begin(115200) and an echo, so the receiver is on.
void setup() { Serial.begin(115200); pinMode(13, OUTPUT); pinMode(3, INPUT); }
void loop() { digitalWrite(13, digitalRead(3)); if (Serial.available()) Serial.write(Serial.read()); }
