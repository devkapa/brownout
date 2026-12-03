---
"brownout": patch
---

On the classic engine, chips clocked by an Arduino or Pico now see each other's outputs change in the middle of an MCU step, in time order. Before, a chip whose input was another chip's output read that input as it stood before the step, so in a 74HC595 chain fed by `shiftOut()` only the first chip got the right bits (the second held 0x00 where it should have held 0x5C), an EEPROM addressed by 595s was written at the address from before the latch pulse, and a 74HC165 loading a 595's outputs, a 74LS161 cascade (RCO into the next counter's ENT/ENP) and a 74HC74 ripple stage missed what happened inside the step. The 28C16 and 28C256 now also replay an MCU's pin edges: a `/WE` pulse from `digitalWrite(LOW)` then `digitalWrite(HIGH)` lasts a few microseconds and was almost always missed, so most bytes an EEPROM programmer sketch wrote never landed. Circuits without such a chain step exactly as before. The Rust/WASM core already handled both cases.
