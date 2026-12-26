// SLEEP1 (brownout release blocker 56): avr/sleep.h and the watchdog on an Uno.
// Boot: prints "mcusr=<MCUSR>" (then clears it and stops the watchdog, as a
// sketch must after a watchdog reset: WDRF holds WDE set). After a watchdog
// reset (WDRF set) it stops there.
// D4 open: INT0 test. Power-down with INT0 armed LOW on D2; the routine raises
// D13 (naked: sbi as its first instruction). Prints "dm=<millis() across the sleep>".
// D4 grounded: watchdog test. Interrupt mode at 16 ms (WDP 0), six power-down
// sleeps, each wake toggling D13 in WDT_vect; then System Reset mode at 16 ms.
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>

ISR(WDT_vect) { PINB = _BV(5); }
ISR(INT0_vect, ISR_NAKED) { asm volatile("sbi 0x05,5\n\tout 0x1d,r1\n\treti"); }

void setup() {
  uint8_t boot = MCUSR;
  MCUSR = 0;
  wdt_disable();
  Serial.begin(115200);
  Serial.print("mcusr=");
  Serial.println(boot);
  Serial.flush();
  DDRB = _BV(5);
  if (boot & _BV(WDRF)) {
    for (;;) {}
  }
  pinMode(4, INPUT_PULLUP);
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  if (digitalRead(4)) {
    delay(10);
    unsigned long m0 = millis();
    EICRA = 0;
    EIMSK = _BV(INT0);
    cli();
    sleep_enable();
    sei();
    sleep_cpu();
    sleep_disable();
    unsigned long m1 = millis();
    Serial.print("dm=");
    Serial.println(m1 - m0);
    Serial.flush();
    for (;;) {}
  }
  cli();
  wdt_reset();
  WDTCSR = _BV(WDCE) | _BV(WDE);
  WDTCSR = _BV(WDIE);
  sei();
  for (uint8_t i = 0; i < 6; i++) {
    sleep_enable();
    sleep_cpu();
    sleep_disable();
  }
  cli();
  wdt_reset();
  WDTCSR = _BV(WDCE) | _BV(WDE);
  WDTCSR = _BV(WDE);
  sei();
  for (;;) {}
}

void loop() {}
