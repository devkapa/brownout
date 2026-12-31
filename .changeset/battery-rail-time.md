---
"brownout": patch
---

Boards on a battery take less processor time on the Rust/WASM core, with every reading and edge unchanged. A battery's voltage moves with every load that switches, and each move is followed through the timing capacitors and the 555s' CTL capacitors on it; the parts of that work whose answer was already known are no longer repeated, and a node many chips read alike is checked against their logic levels once. A breadboard computer on a battery takes about 18 % less than in 0.11.0-next.4, and less than before its 555s had a CTL pin.
