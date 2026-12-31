---
"brownout": minor
---

LEDs have a series resistance, on both engines. An LED was a bare exponential, so its forward voltage barely rose past 20 mA: a red LED held at 2.0 V carried 0.96 A, where its datasheet says 0.1 A. Each LED in the bundled library now has the resistance of its datasheet curve: 1.6 ohm for red, 3.7 for yellow and amber, 5.8 for green, 10 for blue and white, and 19 for each segment of a 7-segment display. The resistance follows the LED's own colour and forward voltage, so an LED recoloured by its params has its new colour's. `rs` on an `led` or 7-segment (`rs_r`, `rs_g`, `rs_b` on an `rgb_led`, `rs1`, `rs2` on a `bicolor_led`) sets it by hand, and 0 is the old law. `electrical_specs.rs` sets it for an `led` or 7-segment library part, and a named one without it keeps the old law while its colour and voltage are the part's own; RGB and bicolour LEDs take each colour's value from the library's `led`s.

What changes on an existing circuit:

- The forward voltage at 20 mA is the same. Below it an LED drops a little less, so it passes a little more: from 5 V through 330 ohm, 0.5 % more in a red LED, 2 % in a green one, 6 % in a blue one or a 7-segment segment.
- An LED driven past its rating passes far less current. A red LED straight across a stiff 3 V supply takes 0.66 A, not more than 50 A, and takes longer to burn out.
- A capacitor discharged into an LED is limited by the LED too.
- `ElectricalSpecs` gains `rs`.
