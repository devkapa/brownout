---
"brownout": patch
---

A 555 that is the only chip on a bench supply limited to less than it draws settles at its 4.05 V power-on edge instead of dropping out and back, and on nearly every board switches at the same instant at any frame length. A few boards with a small capacitor on CTL can still differ. Two or more 555s that share a ground lead on such a supply can still stop the board.
