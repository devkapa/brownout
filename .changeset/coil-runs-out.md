---
"brownout": patch
---

A coil whose current runs out through a diode, an LED or a transistor now stays at zero. Since 0.11.0-next.0 the core could leave a large false current in it: 183 mA in an LED in series with a 5.9 mH coil that had 5 V at both ends, and kiloamperes in a 10 uH coil with a plain flyback diode, where the coil's end current is 0. The false current could burn an LED, a diode or a resistor in a single switch-off, and slowed the board down while it lasted. Coils driven straight from a chip's or an Arduino's pin network were not affected.

A capacitor beside a coil that a diode or an LED blocks now charges to the right voltage. Since 0.11.0-next.0 it could settle far off: 10 uF behind 10 kohm stopped at 7.5 V where it should pass 10.8 V. And a board with coils coupled at 0.99 and a blocked diode no longer builds up current of its own. Where the same part of the circuit also rings with a period under about 4 us, such a slow capacitor can still settle too low.
