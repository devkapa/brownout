---
"brownout": patch
---

DMA paced by a Pico PWM slice now makes one transfer at each wrap, which is how a Pico plays sampled audio. Everything
after the first wrap was sent at once, so only the last sample was heard. A sleeping Pico no longer stops for good when an
edge that arrives between two steps wraps a slice that a DMA channel waits for.
