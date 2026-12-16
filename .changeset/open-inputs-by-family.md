---
"brownout": minor
---

An IC input with nothing connected now reads by its logic family, on both engines. An open 74LS (bipolar TTL) input reads HIGH, as real TTL does, in every 10 ms bucket; before, it read HIGH only about 70 % of the time, at random. An open 74HC or CD4000 (CMOS) input is undefined and floats, as before, and that now includes the 74HC74's /PRE and /CLR and the CD4511's /LT and /BL, which used to be pinned HIGH although neither chip has a pull-up: tie them, as on a real bench. The CD4017's and CD4060's RESET float too; a comment said they resolved LOW, which the engine never did. The 74LS47's /LT, /RBI and /RBO still read HIGH (real on-chip pull-ups). A chip reads its pins the same seated in a breadboard as loose: a pin alone on a strip is open either way.
