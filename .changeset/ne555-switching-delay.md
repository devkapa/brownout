---
"brownout": minor
---

On the Rust/WASM core, the NE555 takes time to switch. Its output and its discharge pin go low 500 ns after THR or RESET asks for it (the typical figure of the Philips datasheet; assumed for RESET, which no datasheet gives), and high 115 ns to 1.4 us after TRIG does, by how far TRIG goes below its threshold (the 25 C curve of TI's NE555 datasheet). They used to switch at once.

What changes on an existing circuit:

- Every 555 clock runs a little slower. With Ra no larger than Rb the period grows by about 3 us: 0.3 % at 1 kHz, 3 % at 10 kHz and about 25 % at 100 kHz. A larger Ra adds more (9 us at ten times Rb). The formula `1.44 / ((Ra + 2 Rb) C)` never included it.
- A 555 whose TRIG passes back over a third of the supply while THR is still over two thirds chatters, about a million switches a second, as a real one does, until its capacitor has discharged. The core used to stop with an error there and hand the circuit to the classic engine. Each switch is simulated, so such a circuit runs slower than real time while it lasts.
- Two 555s that share a TRIG and a signal on CTL, and one whose TRIG moves faster than about 1 V/us against a signal on CTL, no longer stop the core.
- A 555 with its output wired straight back to TRIG and THR oscillates at its own delay once it is let run. Loaded in that state it is still declined.
