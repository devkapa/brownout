---
"brownout": patch
---

A Pico PWM slice can now count what is on its B pin. A slice set to count rising or falling edges, or to run while the
pin is high, never saw its input, so frequency counters, tachometers and pulse width or duty cycle meters built on one
read 0 or a stray number. Edge counts are divided by DIV, wrap at TOP, raise the wrap interrupt and drive the A output,
a gated slice keeps its part-counts from pulse to pulse, and only pins given to the PWM are heard. A slice that is
switched off no longer starts counting when its divider is set. Every edge the Pico makes itself is counted, whatever
the step size; a signal from elsewhere in the circuit is still sampled once per engine step.
