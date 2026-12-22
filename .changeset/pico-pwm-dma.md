---
"brownout": patch
---

DMA paced by a Pico PWM slice now makes one transfer at each wrap, which is how a Pico plays sampled audio. Everything
after the first wrap was sent at once, so only the last sample was heard.
