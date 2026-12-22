---
"brownout": patch
---

In trapezoidal mode, a chip that an Uno, Nano or Pico clocks through a wire with a capacitor counts each pulse once. A 74LS161 with 1 nF on its clock could count 10 pulses of 14: the solve that starts each edge can be 1 ns long, and the trapezoidal rule then swung the wire between about 0 and 10 V. The solves placed at a board's edges now use backward Euler. The default mode is unchanged.
