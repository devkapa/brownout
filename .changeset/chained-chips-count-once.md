---
"brownout": patch
---

A clocked chip fed by a chip that an Uno, Nano or Pico clocks no longer counts one edge twice. A 74HC74 clocked by a 74LS161's QA toggled twice when a parallel load or a count raised QA, and could toggle when QA fell; ripple counters, ripple carries, shift registers that clock or load another chip, clears released by another chip, and an EEPROM's /WE behind a 74HC595 had the same fault. Circuits with no board, and boards with no such chain, keep identical results.
