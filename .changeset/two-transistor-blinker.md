---
"brownout": patch
---

Circuits whose transistors switch each other over now run on the classic engine: the two-transistor blinker, the monostable and the resistor-coupled latch, with NPN, PNP or MOSFET transistors. Before, a blinker with matched halves sat for ever with both transistors half on, and with any mismatch the clock stopped at the first flip. Matched halves now start by themselves, the same way round every time, and a mismatched pair falls to the side its parts take it to. Periods are within 0.5 % of ngspice at the default step sizes (0.9 % with MOSFETs). Pairs are found in the wiring (the limits are in docs/physics-model-boundaries.md), so boards without one step exactly as before, unless a step fails at the 10 ns floor: with a transistor on the board the engine then looks for where the circuit jumps to before it gives up.
