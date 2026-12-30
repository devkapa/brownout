---
"brownout": patch
---

- On the Rust/WASM core, a pulse source's cycle now starts at exactly the time `delay + cycle × period` rounds to. Before, it was rounded twice and could begin one float step before a reading taken at the same instant, so that reading saw the wrong side of the edge. A battery feeding a load through a pulse-driven switch read its load current two to three times the allowed error off at such instants; it now matches the closed form.
