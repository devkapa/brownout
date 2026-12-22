---
"brownout": patch
---

The Pico's four DMA pacing timers now run at X/Y of the system clock, as the RP2040 datasheet has it, so samples paced by
one play at the right speed. They ran at Y/X, which for any audio rate meant all at once.
