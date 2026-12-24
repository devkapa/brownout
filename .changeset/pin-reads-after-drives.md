---
"brownout": minor
---

An Uno, Nano or Pico program that drives a pin and then reads one now reads the circuit as the drive left it. The board
used to sample its inputs once per engine step, so a button matrix or keypad scanned with no wait named the wrong
button, a pull-up read low just after it was turned on, and `analogRead` just after a `digitalWrite` returned the
voltage from before it. Such a read now solves the circuit up to its own cycle first, line capacitance and gate delays
included, whatever the step size. On wiring that remembers (capacitors, gates, counters) the step is solved again with
each drive at the moment the program made it, so a counter clocked through a gate no longer misses clocks,
and a circuit whose transistors switch each other over in that step gets through it a second time. Programs that
do not read what they drive run as before, and circuits with no board are untouched. A core can opt in through
`MicrocontrollerCore.setStepPinSync`.
