---
"brownout": minor
---

Circuits with a loop of logic gates now start. An SR latch built from a 74LS00, a pair of cross-coupled inverters or a NOR latch used to leave the clock at 0; it now powers up on one fixed, documented side and sets, resets and holds. A loop with no stable state (an inverter fed back to itself, a ring of three) reads as its average voltage and raises the new `gate_loop_oscillation` warning with the frequency its gate delays give, and the rest of the circuit keeps running.
