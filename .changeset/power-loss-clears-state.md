---
"brownout": minor
---

Latches, flip-flops, counters, registers, the 555, RAM, the HD44780 and the MAX7219 now forget what they held when their supply is lost during a run, and power up as they do in a new circuit. A sag that stops short of that, such as a 5 V rail pulled to 4 V by a motor, clears nothing. They used to come back exactly as they were even from 0 V. EEPROMs keep their contents.
