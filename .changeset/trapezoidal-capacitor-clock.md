---
"brownout": patch
---

In trapezoidal mode, a chip that an Uno, Nano or Pico clocks through a wire with a capacitor counts each pulse once. A 74LS161 with 1 nF on its clock could count 10 pulses of 14: the solve that starts each edge can be 1 ns long, and the trapezoidal rule then swung the wire between about 0 and 10 V. The solves placed at a board's edges now use backward Euler. The default mode is unchanged. In trapezoidal mode a circuit that should ring loses energy faster beside a board that keeps driving such a wire, or one its program reads back: a 503 Hz LC tank that starts at 2.0 V had 0.76 V left after 20 ms, against 1.90 V before.
