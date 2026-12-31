---
"brownout": minor
---

The NE555 draws the supply current TI's datasheet gives as typical, in both engines. With nothing on its output it takes 3 mA at 5 V and 10 mA at 15 V with the output low, and 2 mA and 9 mA with it high. It used to take about 5 to 6 mA at any supply and either level. (The classic engine leaves out the CTL pin's own divider, 0.07 mA per volt.)

- Its low output pulls harder: 7 ohm instead of 20, and 0.02 V (5 V) to 0.06 V (15 V) from ground with no load instead of 0.1 V. At 15 V and 50 mA it reads 0.41 V, TI 0.4 V. It read 1.1 V.
- Its high output keeps its 20 ohm and sits 0.03 V (5 V) to 0.16 V (15 V) under the supply with no load instead of 0.1 V. Into a light load a real bipolar 555's is about 1.4 V under, which is still not modelled.
- Batteries drain, supplies sag and current-limited supplies fold back by the new draw. Timing on a stiff supply does not change; a timing resistor fed from OUT sees OUT's new levels.
