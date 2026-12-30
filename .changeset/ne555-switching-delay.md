---
"brownout": minor
---

On the Rust/WASM core, the NE555 takes time to switch: its output and its discharge pin go low 500 ns after THR or RESET asks for it (the typical figure of the Philips datasheet; assumed for RESET, which no datasheet gives) and high 200 ns after TRIG does (provisional). They used to switch at once.

What changes on an existing circuit:

- Every 555 clock runs a little slower, by roughly 1 us a period where Ra is no larger than Rb: 0.1 % at 1 kHz, and about 10 % at 100 kHz, as on a real NE555. A larger Ra adds more (1.8 us at ten times Rb). The formula `1.44 / ((Ra + 2 Rb) C)` never included it.
- A 555 whose TRIG passes back over a third of the supply while THR is still over two thirds chatters, about a million switches a second, as a real one does, until its capacitor has discharged. The core used to stop with an error there and hand the circuit to the classic engine. Each switch is simulated, so such a circuit runs slower than real time while it lasts.
- A 555 with its output wired straight back to TRIG and THR oscillates at its own delay once it is let run. Loaded in that state it is still declined.
