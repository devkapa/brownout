---
"brownout": patch
---

Pico PWM outputs and phase-correct mode now follow the RP2040 datasheet. A phase-correct slice whose TOP is 0 no longer
hangs the simulation. A phase-correct output goes high while its count is below CC (it never did), its period is
2 x (TOP + 1) counts, and it raises one wrap interrupt a period. Every PWM output is right from the moment its slice is
switched on, where it was low until the first wrap, and follows a write to the counter or to the inversion bits at once.
The EN register reads back, so an atomic write that starts one slice no longer stops the others.
