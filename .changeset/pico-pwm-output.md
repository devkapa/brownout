---
"brownout": patch
---

Pico PWM outputs and phase-correct mode now follow the RP2040 datasheet. A phase-correct slice whose TOP is 0 no longer
hangs the simulation. The output of a free-running phase-correct slice goes high while its count is below CC (it never
did), a phase-correct period is 2 x (TOP + 1) counts, and it raises one wrap interrupt. A free-running output is right from
the moment its slice is switched on, where it was low until the first wrap, and follows a write to the counter or to the
inversion bits at once. A gated slice no longer loses a wrap that is due as its gate closes. The EN register reads back,
so an atomic write that starts one slice no longer stops the others.
