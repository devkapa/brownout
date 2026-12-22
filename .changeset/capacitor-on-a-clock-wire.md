---
"brownout": patch
---

A chip on a wire with a capacitor counts each edge an Uno, Nano or Pico makes there once. A 74HC74 whose CLK had even 10 pF on it could toggle twice for one pulse: once when the board drove the wire, and again when the wire was seen to rise. Its edges are now found where the wire crosses the chip's threshold, so a pulse too short to charge the capacitor counts as none, a data line that lags its clock shifts in the bit it still holds, and a 74HC595, an HD44780 or a MAX7219 behind an RC filter sees what gets through. It covers every part that remembers (an inductor, a transistor's gate) and wires from one chip to the next. A board that clocks a chip this way takes more solves, about seven for each edge. A board with no such wire keeps the same results at the same cost.
