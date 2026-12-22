---
"brownout": patch
---

A Pico PWM slice can now count what is on its B pin. A slice set to count rising or falling edges, or to run while the
pin is high, never saw its input, so frequency counters, tachometers and pulse width or duty cycle meters built on one
read 0 or a stray number. Edge counts are divided by DIV, wrap at TOP and raise the wrap interrupt, a gated slice keeps
its part-counts from pulse to pulse, and only pins given to the PWM are heard. A slice that is switched off no longer
starts counting when its divider is set.
