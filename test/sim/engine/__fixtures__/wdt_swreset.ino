// SLEEP2 (brownout release blocker 56): a software reset by the watchdog on
// an Uno or a Nano. Each boot raises D13, counts itself in EEPROM[0] (0xFF
// erased: the first boot) and prints "boot n=<count> mcusr=<MCUSR as the
// sketch reads it>". The first boot drops D13 and arms the watchdog at 15 ms
// (the common software-reset idiom, MCUSR never cleared by the sketch) and
// spins; a later boot prints "run" and toggles D13 every 10 ms for good.
#include <EEPROM.h>
#include <avr/wdt.h>

void setup() {
  DDRB = _BV(5);
  PORTB = _BV(5);
  uint8_t mcusr = MCUSR;
  uint8_t n = EEPROM.read(0);
  EEPROM.write(0, n + 1);
  Serial.begin(115200);
  Serial.print("boot n=");
  Serial.print(n);
  Serial.print(" mcusr=");
  Serial.println(mcusr);
  Serial.flush();
  if (n == 0xFF) {
    PORTB = 0;
    wdt_enable(WDTO_15MS);
    for (;;) {}
  }
  Serial.println("run");
  Serial.flush();
}

void loop() {
  delay(10);
  PINB = _BV(5);
}
