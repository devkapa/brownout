---
"brownout": patch
---

A 555 with a capacitor on CTL, on a bench supply that can only just carry it, runs once the capacitor has charged. It could stay off for good with its supply at full voltage, and no error. The same goes for a gate whose output charges a capacitor; clocked, on a supply right at its limit, it can now stop the board with an error instead.
