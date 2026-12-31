# Physics model scope

Brownout is a deterministic, lumped-circuit simulation engine. It solves the
electrical circuit and selected thermal, mechanical, firmware, and instrument
models together. It is designed to explain cause and effect and to catch common
bench mistakes. It is not a field solver, a production SPICE sign-off tool, or
a substitute for a component datasheet and measurement.

Each device model declares its identity and an **Included / Not included**
envelope; host applications should surface that summary for each selected
component (de:volt's Inspector, which this engine was extracted from, does).
Results outside that stated scope are estimates.

## What a displayed value means

- A voltage or current is shown only when the engine produced a finite solved
  value. Missing telemetry is shown as unavailable, never converted to zero.
- Component current labels state their reference direction or aggregation.
  Multi-channel package totals are not presented as a single-pin current.
- Power is derived only where voltage and signed current share an unambiguous
  terminal reference.
- Temperatures are values from the declared lumped thermal profile. They are
  not package-surface measurements or a detailed junction-temperature map.
- A solver warning means the last operating point did not meet the numerical
  convergence or residual contract. Do not treat that frame as physical data.

## Electrical solver

Included:

- Modified nodal analysis with nonlinear Newton iteration, matrix
  equilibration, pivot/rank checks, residual validation, and rollback on a
  rejected step.
- Adaptive transient stepping with alignment to authored source edges.
  Rewindable circuits use step-doubling error control; live Arduino/Pico
  firmware circuits use a conservative 100 µs ceiling because the external CPU
  cores cannot be rewound for trial replays.
- Backward-Euler capacitor and inductor companions, including configured
  capacitor ESR/leakage and inductor winding/core-loss resistance. Trapezoidal
  companions are available as an opt-in integration method with backward-Euler
  anchoring at marked discontinuities.
- New and cold-reset capacitors/inductors begin with exactly zero stored
  voltage/current. Compact oscillator models start from their powered device
  transitions; the engine does not inject hidden energy into general passives.
- A 1 Tohm numerical node shunt used only to regularize otherwise floating
  matrices. Diagnostics call out isolated catalog inputs and explicit
  resistances near that numerical limit.
- An electrically isolated section (a second battery's loop, an
  optocoupler's LED side, a transformer secondary, a relay coil on its own
  supply) gets its own voltage reference: a 1 S tie to ground from one node,
  a source's negative terminal where the section has one. The section has no
  path to ground, so the tie carries only the node shunts' current, and the
  section's voltages read against that terminal. Sections come from the
  wiring; only the optocoupler, coupled inductor and relay models separate
  their pins into isolated groups, so a section cut off only by another
  multi-channel part (a DPDT pole, a resistor array) still rests on the node
  shunt.
- A chip that conducts only while powered (the 555, 74xx and CD4000 logic,
  the 28C EEPROMs, the HD44780, the SSD1306, the MAX7219 and the LM393) reads unpowered for
  the whole load when its VCC and GND pins are not joined outside it, through
  the wiring and other parts, another such chip counting only once its own
  supply is joined. With no return path for its supply current it cannot
  hold a powered state.
- When a step fails while such a chip's power reading alternates between
  Newton iterates (its own draw pulls its supply below the power-on
  threshold, and its absence lets the supply recover, as when only a
  charged capacitor and resistance feed it), the chip is held powered for a
  1 ps solve with every capacitor at its present charge and every other such
  chip held as it settled. If its supply reads unpowered there but powered
  when the chip is held off at the same instant, the chip starves itself,
  and the step is solved with it held off. A supply that reads unpowered
  either way is still rising through the threshold at the step's start, and
  so is one that read unpowered when the host's step began, in a piece of a
  step the engine splits at a 555's switching point; that step, like one
  whose chip holds its supply or whose held-off solve fails too, is rejected
  as before, and the host lands the crossing with a shorter step. Only a
  step already at the hosts' 10 ns floor, where no
  shorter step is left and the host used to stop, holds such a chip off as
  well: for that one 10 ns step, after which it turns on as soon as its
  supply can carry it.
- Rail-referenced, finite-resistance digital and MCU outputs, real internal GPIO
  pulls, board idle current, IC quiescent current, and conservative supply-current
  routing for modeled active parts.
- Same-solve piecewise voltage/current limiting for declared bench supplies,
  regulators, converters, and op-amp outputs. A limiting regime is an
  instantaneous compact-model constraint, not a simulated control-loop waveform.
- Latched-open resistor, fuse, diode/LED and passive-network failures remove
  their electrical branch. Resetting a failure re-solves the restored topology
  before a new reading is published.
- Latched engine warnings (`SimWarning`) beside failures: a BJT or MOSFET
  whose committed collector/drain current exceeds its catalog `i_c_max` for
  100 us of accepted simulated time (`transistor_overcurrent`), and an
  inductor, relay coil, or motor winding whose floating net carries a
  transistor or mechanical switch and no diode-like part (`missing_flyback`,
  evaluated from the loaded graph), and a supply-gated chip that cannot power
  up on its rail (`rail_ic_power_chatter`): at the hosts' 10 ns floor its
  power reading alternates with no state that holds, its own pins loading the
  supply back below its power-on level, so the step fails and the clock
  stops there, as it did before, now with the chip named and the level its
  supply is stuck at on the warning's detail line. A
  warning is advisory: it changes no
  stamp, so the trajectory is bit-identical with or without it, and it
  latches once per condition per component until `resetFailures()`. Neither
  is a damage model — no SOA, no self-heating, no observed kickback; parts
  without a catalog rating stay silent, and driver ICs with internal clamps
  (ULN2003/2803, L293D, TB6612) are not treated as switches.
- A logic chip whose supply falls below its working range (90 % of its catalog
  minimum: 4.275 V for LS, 1.8 V for 74HC, 2.7 V for CD4000) stops driving but
  still remembers. It forgets only once the supply is below 2.5 V for LS, 1.0 V
  for 74HC and 1.5 V for CD4000; 2.5 V for the 555, 1.5 V for the HD44780 and
  2.0 V for the MAX7219. These levels are assumptions: data sheets seldom give
  one. Latches, flip-flops, counters, registers, the 555's flip-flop and RAM
  then power up as in a new circuit: cleared, a 74LS189 at its preloaded
  contents or all ones. Real parts power up at random. EEPROMs keep their
  contents. The SSD1306 and BMP280 are set up again after any time spent below
  their working range.
- The NE555 on the Rust/WASM core takes time to switch. Its output and
  discharge pins go LOW 500 ns after THR asks for it (the data sheet's typical
  figure; 2 us at most) and after RESET does (assumed, no data sheet gives it),
  and HIGH 115 ns to 1.4 us after TRIG does, by how far TRIG goes below its
  threshold (TI's typical curve at 25 C, read by eye and carried on from
  1000 ns to the threshold itself). A trigger that is still falling is taken to
  switch the chip at the curve's pace for where it stands at each moment, which
  no data sheet states. On a real chip the times also vary with the temperature
  and the part, and THR's with how far it goes over. The output's own rise and
  fall take no time.
- The NE555 draws TI's typical supply current with no load: 3 mA at 5 V and
  10 mA at 15 V with its output low, 1 mA less with it high, on a straight
  line between and beyond. Its LOW output is within 0.08 V of TI's typical
  figures up to 50 mA and stays under them above that (0.76 V at 100 mA and
  15 V, TI 2 V). Its HIGH output is 0.3 to 0.5 V under TI's at 100 mA, and too
  close to the supply into a light load: about 0.2 V under 15 V at 1 mA, where
  a bipolar 555 sits 1.4 V under. The figures are for 25 C and do not move with
  the temperature.
- The NE555's CTL pin on the Rust/WASM core sits on the chip's own divider,
  5 kohm to VCC and 10 kohm to GND, and sets both thresholds: THR resets above
  it and TRIG sets below half of it, so a resistor, capacitor or source on the
  pin moves them. The divider draws a fifteenth of a milliamp per volt of
  supply. Comparator offsets and input bias currents are not modelled,
  and the divider's resistors are the nominal 5 kohm (real ones differ from
  chip to chip together, which moves CTL's source resistance but not its two
  thirds). While CTL stands under 0.2 V, as its capacitor charges at
  power-on, THR resets the chip only from 0.2 V above it, a chosen value: the
  output is high from the first instant unless THR is that far up already, and
  with CTL on ground it goes low once THR reaches 0.2 V. More than 0.1 V across
  the timing capacitor's own series resistance (20 ohm at 5 mA) can stop the
  simulation there.
  With a signal generator on CTL, TRIG or THR the edges are within
  0.1 us of the waveforms' own crossings on an ideal supply; on a `bench_psu`
  or battery, whose rail is solved too, they can move by up to about 10 us with
  the size of the frames. The classic engine does not model the pin: it reads 0 V or whatever
  is wired to it, and the thresholds stay at a third and two thirds of the
  supply.
  A signal generator with neither pin on the supply (riding on a divider) is
  the exception: in long frames its edges can come late or be missed. A 555
  whose OUT sinks a load through a resistor in its own ground pin can stop the
  simulation, since switching moves the ground enough to undo the switch.
- Loops of plain gates (`74ls00`, `74hc14` and the other combinational parts).
  A latch of like gates powers up on one fixed side, not a random one: the
  loop's gate outputs start low and move one at a time, a gate just upset by
  the last move first, otherwise the earliest in the circuit's part order (then
  pin order). So the first gate of a cross-coupled NAND or inverter pair comes
  up high. A race between two gates (both inputs of an SR latch released
  together) ends the same way. Where unlike thresholds or loads already favour
  one side, the latch may take that side instead. Either way it is the same at
  every step size. Real parts fall whichever way their mismatch and noise push
  them.
- A loop with no stable state (a ring of an odd number of inversions) whose
  only timing is its gates' own delays is not stepped cycle by cycle, which
  would take millions of steps per simulated millisecond. Its outputs sit at
  the average of their family's high and low levels, behind the usual output
  resistance, and `gate_loop_oscillation` warns once for each chip on the loop,
  with the frequency the delays give where the loop can be traced. Combinational
  gates fed by the ring average too; a flip-flop or counter clocked by it holds
  its state. The loop is judged again when an input around it changes or
  something else moves its nets. A few contrived loops that would find a stable
  state only by a lucky order of moves are shown as averages too. A loop timed
  by a capacitor, such as a Schmitt-trigger RC oscillator, is simulated in
  full, unless its capacitors add less than about a tenth of the gates' delay.
- A true DC operating point (`dcOperatingPoint()`) with a gmin-stepping,
  source-stepping, and pseudo-transient rescue ladder for hard nonlinear
  startups.

Not included:

- Distributed transmission lines, electromagnetic coupling, breadboard/contact
  resistance, wire inductance, antenna behavior, or PCB field effects.
- General shot, flicker, and Johnson noise propagated through a frequency-domain
  network.
- A topology-independent per-net Thevenin/output-resistance calculation.
  Connected floating islands or weak paths that are not an isolated catalog
  input or an explicit extreme resistor may not receive a high-impedance badge.
- Convergence for every pathological nonlinear startup. A circuit that still
  fails the convergence contract after the rescue ladder is surfaced as
  unresolved, never silently approximated.
- Arbitrary SPICE model cards or production corner qualification. The SPICE
  netlist subset and its per-parameter fidelity notes are documented in
  `docs/spice-subset.md`.

## Semiconductor and IC models

Included:

- Ambient-dependent junction thermal voltage and forward-voltage drift.
- Shockley diode/LED conduction, zener/TVS breakdown, Ebers-Moll BJT DC behavior
  with optional forward Early effect, level-1 MOSFET regions/body diodes, and
  lumped Cgs/Cgd Miller coupling within their disclosed envelopes.
- Transistor pairs that switch each other over (a blinker, a monostable, a
  latch). The switch itself is instantaneous for BJTs, which have no junction
  capacitance; where it ends, and which side a mismatched pair falls to, is
  found with an equal small capacitance on every node. An exactly matched pair
  falls to a fixed side instead of resting on its balance point. After an edit
  or a button press the pair goes on from the voltages it had, so a latch keeps
  the side it was set to until its supply goes away. Such pairs are
  found in the wiring: loops of two to four transistors, each driving the next
  through at most three passive parts in a row, with no more than four pins on a
  net between two parts or on an emitter's net that carries the signal. A loop
  outside those limits, one through an op-amp or another chip, or a ring of
  three or more capacitor-coupled stages can rest on its balance point or flip
  late, without an error. So can a pair beside an op-amp that has a supply of
  its own, unless a wire joins the two grounds.
- JFET (Shichman-Hodges), SCR/triac latching regimes, optocoupler, crystal
  (motional-branch), analog switch, and K-coupled inductors/transformers.
- Supply-aware regulators, converters, logic families, MCU GPIO, common drivers,
  timers, displays, and sensors with finite output strength where modeled.
- Op-amp dominant-pole bandwidth, slew-rate limiting, rail headroom, finite
  output resistance/current, quiescent current, and output-current limiting for
  the explicitly identified op-amp variants.

Not included:

- Semiconductor layout effects, avalanche energy, MOSFET subthreshold detail,
  voltage-dependent capacitance and complete gate-charge curves, BJT junction
  capacitance/charge storage/high-injection behavior, reverse base-emitter
  breakdown, or every second-order
  datasheet limit.
- In a two-transistor blinker or monostable, each flip drives a base negative by
  about the supply voltage. A real small transistor's base-emitter junction
  breaks down in reverse near 5 to 6 V and cuts that short. The engine's does
  not, so above about a 5 V supply its periods and pulses read longer than a
  real build's, unless a diode protects the junction.
- Op-amp input noise, full distortion spectra, input offset/bias-current
  distributions, common-mode phase reversal, or a vendor transistor-level
  macro-model.
- Switching-regulator ripple, EMI, control-loop stability, and magnetics
  saturation. DC-DC converters use an averaged power-flow model with
  instantaneous piecewise limits. The identified buck module is non-isolated,
  so its input and output negative terminals share one internal return. Its
  maximum-duty ceiling uses a fixed 1.5 V dropout assumption; real dropout
  varies with current, temperature, switch loss, diode loss and inductor DCR.

## Temperature and environment

Included:

- Ambient temperature feeds junction laws, thermistors, battery cold behavior,
  and any identified lumped package thermal profile.
- Thermistor self-heating uses its configured dissipation factor and thermal
  time constant.
- Identified regulators, op-amps, resistors, and indicator LEDs use a one-pole
  body/junction temperature model with explicit package assumptions. Regulators
  with declared protection use reversible thermal-shutdown hysteresis.
- Ambient light drives the LDR using a GL5528-class power-law curve.

Not included:

- Multi-pole transient thermal impedance, heatsink geometry, airflow, enclosure
  gradients, heat transfer between nearby components, or temperature-dependent
  aging.
- Humidity, moisture, pressure, magnetic field, or automatic optical coupling
  between an LED and light sensor.
- Electrolytic cold-aging, detailed resistor temperature coefficients, and a
  fully temperature-dependent transistor mobility/beta model unless a component
  disclosure says otherwise.

## Batteries and electromechanics

Included:

- Exact catalog battery identities use chemistry-shaped open-circuit voltage,
  depletion- and temperature-dependent internal resistance, and rollback-safe
  coulomb counting. Legacy/custom batteries stay on a labeled generic model.
- DC motors include winding resistance/inductance, back-EMF, torque, inertia,
  friction, and configured load torque.
- Hobby servos decode command pulses and move toward the target with a
  supply-dependent finite speed.
- Relays include coil inductance and pull-in/drop-out hysteresis; steppers track
  coil current and full-step phase.

Not included:

- Battery diffusion/recovery, Peukert-rate effects, self-discharge, aging,
  cell imbalance, rechargeable chemistry, and internal heat generation.
- Gear backlash, servo acceleration/stall torque/control hunting, brush arcing,
  motor magnetic saturation, bearing wear, and mechanical coupling between
  separate components.
- Relay contact bounce, contact wear/welding, and mechanical acoustic effects.

## Oscilloscope, logic analyzer, and analyses

Included:

- Uniform probe output inside the integration loop. Values between accepted
  solver states use linear dense interpolation; the reported effective rate and
  Nyquist limit are capped by the coarsest accepted solver interval in the
  acquisition. Source/event discontinuities are step-aligned, and gaps remain
  explicit.
- Per-channel DC or AC coupling, a declared 12-bit ADC, calibrated timebase,
  trigger/cursor/measurement provenance, and deterministic front-end display
  noise that is fixed for one acquisition.
- Logic-analyzer auto thresholds come from exact receiver VIL/VIH envelopes;
  mixed receiver families require a manual threshold, and the host should
  disclose the electrically undefined band around its midpoint display decision.
- Clean solved samples remain separate from optional display noise. Exports and
  measurements identify the domain they contain.
- DC operating point, parameter sweep, AC sine/DFT sweep, linearized
  small-signal AC, and seeded Monte Carlo analyses use convergence-checked
  steps and preserve exact catalog identity.

Not included:

- Physical probe capacitance/resistance and multimeter burden applied back into
  the circuit. Instruments are ideal observers unless the circuit explicitly
  includes the corresponding load.
- Analog front-end clipping/recovery detail, calibration drift, full ADC INL/DNL,
  alias-rejection filters, and circuit-derived broadband noise.
- Probabilistic receiver behavior, metastability, or a three-valued digital
  trace inside the VIL-to-VIH indeterminate band.
- Noise analysis in any form. The driven AC sweep is a transient measurement,
  so nonlinear results can depend on stimulus amplitude; the linearized
  small-signal AC analysis is amplitude-independent by construction but valid
  only near the operating point it linearizes.

## Validation contract

The analytical reference suite is documented in
`docs/physics-reference-benchmarks.md`, which also records the measured
agreement with ngspice on the documented SPICE subset. Passing it demonstrates
agreement only inside each benchmark's stated validity envelope and error
budget. Every new physics model should add at least one analytical,
datasheet-envelope, conservation, or state/rollback regression before its
documented claims are expanded.
