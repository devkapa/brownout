/**
 * The kinds the core runs (CORE_IMPLEMENTED_KINDS) but a host is not yet allowed to route to it
 * (CORE_SUPPORTED_KINDS), each with the reason and the ruling that keeps it there, and the both-engine
 * comparisons that fail for it by design ("named not-yet rows") with the numbers behind each.
 *
 * Two tests hold this file to the code, so neither can rot:
 *  - test/core/promoted-kinds-fixtures.test.ts asserts IMPLEMENTED minus SUPPORTED is EXACTLY the kinds named here
 *    (a fifth unpromoted kind, or a silent promotion, fails it);
 *  - test/core/equivalence/skeleton-fixtures.test.ts asserts a skeleton of an unpromoted kind either passes or has a
 *    row below, and that a row below still fails (a row that starts passing must be deleted, and the kind judged for
 *    promotion).
 *
 * Truth below is an independent computation outside both engines (ship-logs/p0-mag/5-truth: the matrix exponential of
 * the piecewise-linear ODE, or fixed-step RK4 for the thermistor, h and h/2 agreeing at 1e-15); errors are in W0
 * units (tolerance.ts: 100 uV + 1e-3 relative for volts, 1 nA + 1e-3 relative for amps, of the truth).
 */

export interface UnpromotedKind {
  readonly kind: string;
  /** The ruling that keeps the kind implemented but unpromoted. */
  readonly ruling: string;
  readonly reason: string;
}

export const UNPROMOTED_KINDS: readonly UnpromotedKind[] = [
  {
    kind: "inductor",
    ruling: "R147",
    reason:
      "Implemented by P0-MAG, not promoted. The skeleton fails against classic and against the truth: the core's winding current carries an offset of V * 0.1 us / L after every pulse-source edge (5.0e-5 A on the skeleton, 1 to 6 W0 for 400 us after an edge) and reads the 1 us ramp as a midpoint step (README Sources point 3).",
  },
  {
    kind: "coupled_inductor",
    ruling: "R147",
    reason:
      "Implemented by P0-MAG, not promoted. The core is right and classic's 1 ms backward Euler step is wrong by up to 87000 W0, but the core is 1.0 to 5.7 W0 off the truth on the secondary current for about 1 ms after each edge, and reads 24 nA at t = 0 where the truth is 0.",
  },
  {
    kind: "crystal",
    ruling: "R147",
    reason:
      "Implemented by P0-MAG, not promoted. The ring of the motional branch is 47 W0 off the truth after a quarter period and 349 W0 off after ten periods (fixture 102), and a 10 us pulse ramp is read as a step that excites the resonance the ramp would not.",
  },
  {
    kind: "thermistor",
    ruling: "R147",
    reason:
      "Implemented by P0-MAG, not promoted. The core is within 0.7 W0 of the RK4 truth; classic, which stamps the temperature committed a step earlier, is off by up to 415 W0 at its 1 ms step, so the plain comparison against classic fails by design. Promotion waits for a closed-form (truth) counterpart in the table, R134 (3) (a).",
  },
  // W3-C, W3-C2, W3-C3. R174: a kind is promoted when every sample is within W0 of its reference. The tl431 was
  // (W3-C2) and the lm393 was (W3-C3: the step after a flip restarts the trapezoid), and both are promoted.
  // W3-D2: the breakdown law as a second junction-law form on the diode's path. Not every sample is within W0 of its
  // reference (core/src/solve/breakdown_tests.rs; ship-logs/w3d2/NOTES.md), so neither kind is promoted.
  {
    kind: "zener_diode",
    ruling: "R174",
    reason:
      "Implemented by W3-D2 (classic's breakdown law, golden within 4 ulp). The zener regulator into a resistor holds the node to 0.048 W0 of the closed form at six cadences, but the zener current misses W0 (up to 9.7 W0 at the every-event cadence: a W0-correct node at 5.1 V moves a knee current by its error over Vt), so it is not promoted.",
  },
  {
    kind: "tvs_diode",
    ruling: "R174",
    reason:
      "Implemented by W3-D2 (classic's breakdown law and the bidirectional two-knee law, golden within 4 ulp). The TVS clamping a ramp holds its node to 0.14 W0 of the closed form, but its current misses W0 (up to 38 W0), and onto a capacitor the node misses W0 at 1 ms and every event (1.20 and 2.89 W0, as the RC alone does), so it is not promoted.",
  },
  // W3-T1: the BJTs, the device kernel's first catalog kinds. Every sample of their checks is within W0 of its reference
  // (the six-cadence fixtures against the fine reference, the ngspice stage, the skeletons against classic), but classic's
  // `transistor_overcurrent` warning (w3-classic-semantics.md 3.7) has no Rust producer yet, so a promoted BJT board would
  // lose a warning classic gives: promotion waits for it.
  {
    kind: "bjt_npn",
    ruling: "R174",
    reason:
      "Implemented by W3-T1 on the device kernel (R120). Within W0 of the fine reference at every host step of six cadences (bjt-equivalence.test.ts, worst 0.95 W0) and of ngspice on the common-emitter stage (.op 1.1e-5 V, .tran 0.014 % of swing), but transistor_overcurrent has no Rust producer, so it is not promoted.",
  },
  {
    kind: "bjt_pnp",
    ruling: "R174",
    reason:
      "Implemented by W3-T1 with bjt_npn's law at the opposite polarity; within W0 of the fine reference at six cadences (worst 0.28 W0). It waits for transistor_overcurrent with bjt_npn.",
  },
  // W3-F: implemented; the JFETs and the opto wait for a portable suite case (W6-A2), scr and analog_switch for their promotion commits.
  {
    kind: "njfet",
    ruling: "R174",
    reason:
      "Implemented by W3-F: its four extended-semis cases and the ngspice self-biased .op (within W0) pass on CoreEngine (w3f-suites.test.ts, w3f_tests.rs) and its skeleton passes against classic. Every classic suite case that builds it calls SimEngine.dcOperatingPoint, which the gate-1 adapter does not offer (W6-A2), so it has no portable row and the coverage floor cannot count it: promotion waits for the adapter's operating point or a ruling.",
  },
  {
    kind: "pjfet",
    ruling: "R174",
    reason:
      "Implemented by W3-F: the mirrored law; its skeleton passes against classic (0.006 ppm). Every classic suite case that builds it calls SimEngine.dcOperatingPoint, which the gate-1 adapter does not offer (W6-A2), so it has no portable row and the coverage floor cannot count it: promotion waits for the adapter's operating point or a ruling.",
  },
  {
    kind: "opto_npn",
    ruling: "R174",
    reason:
      "Implemented by W3-F: its three extended-semis cases pass on CoreEngine (w3f-suites.test.ts) and its skeleton passes against classic. Every classic suite case that builds it calls SimEngine.dcOperatingPoint, which the gate-1 adapter does not offer (W6-A2), so it has no portable row and the coverage floor cannot count it: promotion waits for the adapter's operating point or a ruling.",
  },
  {
    kind: "scr",
    ruling: "R174",
    reason: "Implemented by W3-F; held here only until its promotion commit records its cases (extended-semis).",
  },
  {
    kind: "analog_switch",
    ruling: "R174",
    reason: "Implemented by W3-F; held here only until its promotion commit records its cases (extended-semis).",
  },
  // W3-F: the triac's classic suite cases pass on the core (extended-semis.test.ts through the adapter), but on its
  // skeleton classic commutes one accepted step late (Q-W3-28) and its sample there is in the old quadrant.
  {
    kind: "triac",
    ruling: "R174",
    reason:
      "Implemented by W3-F (regime kernel, classic's latch as regime_of). Its three extended-semis cases pass on the core, and the core holds the truth at every commutation of its skeleton, but classic flips one accepted step late (Q-W3-28): the sample just after each source edge has classic in the old quadrant, 2.4 V off. Promotion waits for a known-divergence row scoped to classic's accepted step after each commutation.",
  },
  // W7-R7d: the Pico runs on the core (kind 102, the corpus boards agree with classic), but a supply on its 3V3 pin is the
  // back-fed case W7-R7g pinned as blocked, and the core declines it (topology:ic-pins:u).
  {
    kind: "raspberry_pi_pico",
    ruling: "R174",
    reason:
      "3V3 back-fed regulator not ported (W7-R7g); blocked on N1V-K (charged kernels on a sliding supply). Implemented by W7-R7d (kind 102; the corpus boards agree with classic, 5 of 5), but it is not promoted until the regulator lands: its skeleton, a bench supply on the 3V3 pin with USB off, is declined with topology:ic-pins:u.",
  },
];

/**
 * Unpromoted kinds that are BLOCKED and have no portable suite case: the classic suites that build them also need the blocked
 * part (the Pico's are the 3V3 back-fed regulator, W7-R7g), and a corpus board is not a suite case, so the coverage floor
 * (classification-totals.test.ts and gate-reporter.ts) does not ask them for one. Delete the kind from here when it lands.
 */
export const BLOCKED_NO_SUITE_CASE_KINDS: ReadonlySet<string> = new Set(["raspberry_pi_pico", "njfet", "pjfet", "opto_npn"]);

/** The kinds the unpromoted rows name, as a set. */
export const UNPROMOTED_KIND_NAMES: ReadonlySet<string> = new Set(UNPROMOTED_KINDS.map((k) => k.kind));

export interface NotYetRow {
  /** The corpus entry id, as the harness names it. */
  readonly entry: string;
  readonly kind: string;
  /** The numbers: truth, core, classic, first instant. */
  readonly numbers: string;
}

/** Both-engine comparisons that fail by design, one row per entry. */
export const NOT_YET_ROWS: readonly NotYetRow[] = [
  {
    entry: "skeleton/triac",
    kind: "triac",
    numbers:
      "0.0201 s (the end of the source's 0.1 ms rise from -10 V to +10 V, the gate driven at 5 V through 220 ohm since 0.02 s): truth n1 = +1.20879 V (fired forward after the zero-crossing drop-out: 1.2 V + 0.1 ohm x 87.9 mA), core +1.20879 V (0 W0), classic -1.18881 V (still in the reverse quadrant, 1832 W0; rl 0.11187 A where the truth is 0.08789 A).",
  },
  {
    entry: "skeleton/inductor",
    kind: "inductor",
    numbers:
      "0.99 us (inside the 1 us rise): truth i = 2.4418e-4 A and n0 = 4.95 V; core 2.9383e-4 A (+4.97e-5 A, 202 W0) and 5.0 V (a midpoint step, 9 W0); classic 5.3349e-4 A (backward Euler across the whole ramp, 1180 W0). After the edge the core keeps +4.97e-5 A (V * 0.1 us / L), decaying with L / R: 1.05 W0 at 2.002 ms. Classic's 400 us steps are 6 to 289000 W0 off the truth.",
  },
  {
    entry: "synthetic/100-inductor-rl",
    kind: "inductor",
    numbers:
      "5 V through 100 ohm into 10 mH (dcr 2 ohm) from no current. 250 us: closed form i = 4.5192e-2 A, n1 = 0.48079 V; core 4.5201e-2 A (0.2 W0) and n1 = 0.47986 V (1.6 W0, 9.3e-4 V); classic backward Euler 4.5055e-2 A (3 W0) and n1 = 0.49447 V (25 W0). 500 us: n1 truth 0.12793 V, core 0.12770 V (1.0 W0), classic 0.13096 V. Classic's trapezoid equals the core to the digit. 1 ms: core within 0.1 W0.",
  },
  {
    entry: "skeleton/coupled_inductor",
    kind: "coupled_inductor",
    numbers:
      "99.99 us (inside the 100 us rise): truth n1 = 0.43427 V; core 0.43430 V (0.1 W0); classic 0.26032 V (325 W0). Core worst 5.7 W0 on the secondary current rl at 11.2 ms (truth 4.8e-5 A scale), 11 sample-quantities over 1 W0 of 156.",
  },
  {
    entry: "skeleton/crystal",
    kind: "crystal",
    numbers:
      "9.99 us (inside the 10 us rise): truth n2 = 5.0015e-4 V and i = 5.0015e-7 A; core -2.504e-5 V and +2.50e-8 A (5.2 W0 and 350 W0: a midpoint step at 5 us rings the 1 MHz motional branch for 10 periods, the ramp is exactly 10 periods and does not); classic 5.0608e-4 V and 5.0608e-7 A (4.0 W0). The ring left by the step is still 11.3 W0 on the current at 1 ms.",
  },
  {
    entry: "skeleton/thermistor",
    kind: "thermistor",
    numbers:
      "11 ms (1 ms after tempC goes 25 to 60): truth n1 = 1.9453 V, core 1.9453 V (0.7 W0 worst over the run); classic 2.4666 V (it stamps the temperature committed before the step, so its divider lags a whole 1 ms step; 415 W0 worst). Classic and core both lag the ambient change with tau = 3 ms; neither jumps.",
  },
];
