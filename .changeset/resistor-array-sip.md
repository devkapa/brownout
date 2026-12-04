---
"brownout": minor
---

A new component kind, `resistor_array_sip`, with its catalog part `resistor-array-sip`: the Bourns 4608X-102 isolated resistor network, an 8-pin SIP whose four resistors each sit across two adjacent pins (`a1`-`b1` to `a4`-`b4`). Both engines run it exactly as `resistor_array` (the same four channels, the same per-channel overload and the same core record), so it only differs in its rating: 0.30 W per resistor and ±2 % from the datasheet, against the DIP array's 0.125 W and ±5 %. Existing `resistor_array` circuits are unchanged.
