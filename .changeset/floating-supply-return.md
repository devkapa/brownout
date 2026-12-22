---
"brownout": patch
---

A second supply that nothing really ties to the first no longer stops the clock. An MCU board on its own USB supply, wired to nothing else in the circuit, now has its 0 V reference at its GND; before, the reference could land on an unconnected input, the board's rails floated by volts, and logic on them could keep every step from converging. The same now holds for a supply joined to the rest only by a path that does not conduct (two boards that share a signal wire but no ground, a ground wired through an open button): when a step fails, such a supply is held where it was for as long as nothing conducts. Circuits that converged before give the same results, except that a board section with no wire to the rest reads its voltages against its own GND.
