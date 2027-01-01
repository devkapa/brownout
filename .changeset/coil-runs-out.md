---
"brownout": patch
---

A coil whose current runs out through a diode, an LED or a transistor now stays at zero. Since 0.11.0-next.0 the core could leave a large false current in it: 183 mA in an LED in series with a 5.9 mH coil that had 5 V at both ends, and kiloamperes in a 10 uH coil with a plain flyback diode, where the coil's end current is 0. The false current could burn an LED, a diode or a resistor in a single switch-off, and slowed the board down while it lasted. Coils driven straight from a chip's or an Arduino's pin network were not affected.
