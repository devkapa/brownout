---
"brownout": minor
---

On the Rust/WASM core, the NE555's CTL pin (pin 5) works. It read 0 V; it now sits at two thirds of the supply behind 3.33 kohm, as the chip's internal divider puts it (5 kohm to pin 8, 10 kohm to pin 1), and it sets both thresholds: THR resets above CTL and TRIG sets below half of it. A resistor, a capacitor or a voltage on the pin therefore changes the timing, as it does on the bench (pulse-width and frequency modulation, for example). Crossings against a CTL that its own capacitor moves are found from both capacitors' exact curves, with no small steps. Where a signal generator's sine or ramp moves CTL, TRIG or THR, the pins are solved together and every edge lands where the waveforms cross, whatever frames the engine is advanced in; such a 555 costs tens of times what a free-running one does. With no signal on those pins, a 555 with nothing on CTL costs what it did, and so does one with only a bypass capacitor there, once that has charged. One with a capacitor on CTL and another on TRIG or THR is also solved together, in small steps, where their two curves are not both exact against the same supply: a diode, a thermistor or an inductor in the timing path; a bench supply or battery that feeds one of the two while a separate source feeds the other; or a pin 1 that is not held at a steady voltage, on a resistor for example.

What changes on an existing circuit:

- Every 555 draws the divider's current from its supply: 0.33 mA at 5 V, 0.6 mA at 9 V.
- **A 555 whose CTL is wired straight to ground no longer oscillates: its output goes low at power-on and stays there, as a real one's does.** The wire used to have no effect. If a saved circuit has it, remove it or put the usual 10 nF capacitor in its place.
- With nothing on CTL the timing is the same as before. With only a bypass capacitor it is the same once the capacitor has charged (about 0.1 ms for 10 nF); the first pulse after power-on can move by up to that much. The output is high from power-on until the timing capacitor first reaches CTL, as before. A timing capacitor with so much series resistance that more than 0.1 V drops across it as it charges (20 ohm at 5 mA) can stop the simulation beside a CTL capacitor. A capacitor with a leakage resistance lowers CTL by its share (0.03 % for 10 Mohm) and the edges move with it.
- Any chip powered from a signal generator's ramp now starts and stops driving at the instant the ramp crosses its supply limits, whatever frames the engine is advanced in. A long frame could carry its output on past that instant (0.38 V on a capacitor in the worst board measured).

Known limits, both on a signal generator that moves CTL, and both ending in a failed advance (code -7, which the facade reports as `mid-run: livelock`) rather than a wrong edge:

- Two 555s that share the TRIG net and the CTL signal can stop when one of them has THR above CTL as TRIG crosses half of CTL.
- A single 555 can stop there too when TRIG crosses faster than about 1 V/us, which takes a signal in the megahertz.

The classic engine is unchanged: it does not model the pin.
