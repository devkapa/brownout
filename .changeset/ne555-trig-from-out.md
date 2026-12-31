---
"brownout": patch
---

On the Rust/WASM core, a 555 whose TRIG is fed from OUT through its own resistor and capacitor, with THR on another capacitor, keeps running. Where TRIG's capacitor charges in a few microseconds and has no series resistance, on an ideal or bench supply, the output could go high after one pulse and stay there: when THR reached its threshold the chip still read TRIG at the instant of its last switch. Its edges now land where the two capacitors' curves put them. A 555 with TRIG and THR on one capacitor is unchanged.
