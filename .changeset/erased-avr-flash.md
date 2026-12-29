---
"brownout": patch
---

- On the Arduino Uno and Nano, flash that the sketch does not cover now reads 0xFFFF, as erased flash does, not 0x0000. A sketch that reads it with `pgm_read_*` sees 0xFF. Running through it takes one cycle a word, as before.
- A sketch that runs off its end, or jumps into unprogrammed flash, now raises the `avr_erased_flash_executed` warning once per run.
