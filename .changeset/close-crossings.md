---
"brownout": patch
---

On the Rust/WASM core, a chip no longer misses its threshold when another chip on the same node switches within a femtosecond of it. Two 74HC14 inputs on one capacitor, powered from two supplies a few nanovolts apart, could leave one output standing at its old level after a fast edge.
