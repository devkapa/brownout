---
"brownout": patch
---

An Arduino Uno, Nano or Pico reads its pins against its own GND. `digitalRead` and `analogRead` took a pin's voltage above the circuit's 0 V reference, so a board whose GND is not that reference (one on USB beside a battery with no shared ground, one stacked on a battery, one with resistance in its ground wire) read levels and voltages that were off by the difference. Boards whose GND is the circuit's reference read exactly as before.
