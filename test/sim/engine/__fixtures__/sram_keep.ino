// SRAMKEEP fixture (test/core/sram-keep.test.ts, core/src/mcu/avr/boot_tests.rs; arduino-cli 1.4.1, arduino:avr
// 1.8.7, --fqbn arduino:avr:uno, avr-gcc 7.3.0-atmel3.6.1-arduino7): a boot counter and a magic word in .noinit,
// which avr-libc's start-up neither copies nor clears. Each boot reads MCUSR, clears it and stops the watchdog (the
// reset a sketch raises leaves WDE forced on), starts the count afresh when the magic word is missing, counts itself
// and prints "boot <count> mcusr=<MCUSR as read>", then lights D13. A 'w' on the serial input arms the watchdog at
// 15 ms and spins: the watchdog system reset the sketch raises.
#include <avr/wdt.h>

const uint32_t MAGIC = 0x5AA5C33CUL;
uint32_t magic __attribute__((section(".noinit")));
uint16_t boots __attribute__((section(".noinit")));

void setup() {
  uint8_t mcusr = MCUSR;
  MCUSR = 0;
  wdt_disable();
  if (magic != MAGIC) {
    magic = MAGIC;
    boots = 0;
  }
  boots++;
  Serial.begin(115200);
  Serial.print("boot ");
  Serial.print(boots);
  Serial.print(" mcusr=");
  Serial.println(mcusr);
  Serial.flush();
  pinMode(13, OUTPUT);
  digitalWrite(13, HIGH);
}

void loop() {
  if (Serial.available() && Serial.read() == 'w') {
    wdt_enable(WDTO_15MS);
    for (;;) {}
  }
}
