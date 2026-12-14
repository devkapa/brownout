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
  // W3-C, W3-C2. R174: a kind is promoted when every sample is within W0 of its reference. The tl431 was (W3-C2: closed
  // forms at six cadences, ngspice, fixture 127 and its skeleton) and is promoted; the lm393 is not.
  {
    kind: "lm393",
    ruling: "R174",
    reason:
      "Implemented by W3-C as a regime kernel (code 44). Its skeleton, its wave4 cases on the core (5 of 6; the unpowered one declines) and its static goldens pass, but on a Schmitt relaxation oscillator against its piecewise closed form it is within W0 only at a 10 us cadence: coarser cadences reach 2.46 W0 on the levels and 2.7e-2 of a phase on the 4th edge, because the step after each algebraic jump of OUT is backward Euler and the error compounds. It stays unpromoted until step control after output jumps is fixed (W3-D1d's area). Also not ported: the open-supply gating (compile declines), supply-gating chatter and the output_sag diagnostic.",
  },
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
export const BLOCKED_NO_SUITE_CASE_KINDS: ReadonlySet<string> = new Set(["raspberry_pi_pico"]);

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
    entry: "skeleton/inductor",
    kind: "inductor",
    numbers:
      "P0MAG3, against the R174 exact reference (seriesInductorReference): inside the 1 us rise at 0.99 us l1 2.9383e-4 A against 2.4418e-4 (203 W0, the midpoint step across the ramp), 54 of 120 samples over on the currents and 24 on n1 (21.2 W0 at 10.002 ms); rx.a's net while the switch is open reads -5.08e-5 V on the core against the inductor node's 0.05 V (334 W0 at 18.002 ms), a floating net the reference ties to the node through rx.",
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
      "P0MAG3, against the R174 exact reference (fine-reference.ts coupledTransformerReference, exp(A h)): nets within W0 everywhere (n1 0.52, n2 0.84 W0 worst at 21.1 ms); 37 of 351 sample-quantities over, all on 6 elementI targets: rx and sx 6.30 W0 at 24.1 ms (core 1.6007e-6 A, reference 1.6172e-6), rl 5.72 W0 at 11.2 ms (1.1422e-6 against 1.1545e-6), sg, rs and tx 2.50 W0 at 10.2 ms (6.4432e-4 against 6.4271e-4). Each is a decaying winding tail about 1% off (the step controller's per-step tolerance accumulated along the decay, P0-MAG's REL_TOL finding), not the load seed (P0MAG3 fixed that; these numbers are unchanged by it).",
  },
  {
    entry: "skeleton/crystal",
    kind: "crystal",
    numbers:
      "P0MAG3, against the R174 exact reference (seriesCrystalReference, classic's Cs + rs, Ls, C0 decomposition): at 9.99 us (inside the 10 us rise) n2 -3.399e-5 V against 5.0015e-4 (5.3 W0) and the series current -3.40e-8 A against 5.0015e-7 (356 W0, every current target, 5 of 5 samples over): a midpoint step at 5 us rings the 1 MHz motional branch; rx and sx 2.44 W0 at 2 ms.",
  },
];
