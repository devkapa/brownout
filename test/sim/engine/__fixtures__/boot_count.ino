// R176 (EDGEIC6): counts its boots in EEPROM byte 0 (0xFF, erased, reads as none) and reports each over Serial;
// D13 goes HIGH from the second boot on. A power outage that resets the board and keeps the EEPROM makes boot 2.
#include <EEPROM.h>
void setup() {
  byte n = EEPROM.read(0);
  if (n == 0xFF) n = 0;
  n++;
  EEPROM.write(0, n);
  pinMode(13, OUTPUT);
  digitalWrite(13, n >= 2 ? HIGH : LOW);
  Serial.begin(9600);
  Serial.print("boot ");
  Serial.println(n);
}
void loop() {}
