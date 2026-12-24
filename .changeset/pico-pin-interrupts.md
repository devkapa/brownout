---
"brownout": patch
---

A Pico pin interrupt now fires once for each edge. `Pin.irq(handler, Pin.IRQ_RISING)` on a pin that was simply held high
ran the handler again on every engine step, and a held low pin did the same for `IRQ_FALLING`; a five-pulse signal could
count hundreds. Turning on a pull-up just before the interrupt no longer counts as an edge, a level interrupt on a low
pin is raised from the start, and a pin the program drives reads back the level it drives, so
`led.value(not led.value())` toggles. On any board, a pin reading a 74HC165 the program clocks
no longer sees a false pair of edges after each change, and a PIO program waiting for that pin no longer overflows the
stack.
