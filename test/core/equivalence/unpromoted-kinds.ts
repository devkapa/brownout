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
    kind: "crystal",
    ruling: "R147",
    reason:
      "Implemented by P0-MAG, not promoted. The ring of the motional branch is 47 W0 off the truth after a quarter period and 349 W0 off after ten periods (fixture 102), and a 10 us pulse ramp is read as a step that excites the resonance the ramp would not.",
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
  // W3-T2: the MOSFETs on the device kernel. Ruling R177: every charge starts discharged at load, so classic's DC gate
  // seed is a ruled divergence and the start-up is judged against a fine reference (ngspice .tran UIC, RK4), not classic.
  {
    kind: "nmos",
    ruling: "R177",
    reason:
      "Implemented by W3-T2 on the device kernel (R120), level 1 with Cgs/Cgd and the body diode; its overcurrent warning matches classic's (W3-T2c). Not promoted: the start-up window after load (W3-T2b NOTES: 10.6 W0 at 1 us on the ngspice power-on, gate current up to 24 W0 in the first 100 us).",
  },
  {
    kind: "pmos",
    ruling: "R177",
    reason: "Implemented by W3-T2 with nmos's law at the opposite polarity; its overcurrent warning matches classic's (W3-T2c); waits for the start-up window with nmos.",
  },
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
  // W7-R7d: the Pico runs on the core (kind 102, the corpus boards agree with classic), but a supply on its 3V3 pin is the
  // back-fed case W7-R7g pinned as blocked, and the core declines it (topology:ic-pins:u).
  {
    kind: "raspberry_pi_pico",
    ruling: "R174",
    reason:
      "3V3 back-fed regulator not ported (W7-R7g); blocked on N1V-K (charged kernels on a sliding supply). Implemented by W7-R7d (kind 102; the corpus boards agree with classic, 5 of 5), but it is not promoted until the regulator lands: its skeleton, a bench supply on the 3V3 pin with USB off, is declined with topology:ic-pins:u.",
  },
  // W3-O4: the op-amps (codes 41-43) are promoted (src/core/kinds.ts CORE_SUPPORTED_KINDS has the evidence).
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
  // W3-T2c: brownout's own fixture 01 runs on both engines since nmos and pmos joined CORE_IMPLEMENTED_KINDS (W3-T2b).
  // Its four misses are the series LC branch's current, the inductor's R147 offset; its transistors agree.
  {
    entry: "brownout-fixture/01-passive-sensor-transistor-lab",
    kind: "inductor",
    numbers:
      "t = 0: elementI.ind_choke core 5.0e-9 A, classic 0 (5.0 W0); t = 2.5 ms: cap_filter, ind_choke and r_lc_damp core 6.02e-8 A, classic 3.589e-7 A (2.99e-7 A, about 220 W0). No node voltage and no transistor misses.",
  },
  // W3-T2 (R177): the MOS skeletons against classic. Classic is not the reference for a MOSFET's charge (R177); these
  // rows hold the measured distance so a change on either side shows.
  {
    entry: "skeleton/nmos",
    kind: "nmos",
    numbers:
      "R177. Every miss is a current at a settled sample (1, 11, 21 ms, each a phase's DC point): classic carries a gate-charge current where the core reads the cut-off's picoamps (no charge current once the node voltages are steady): vg 1.46e-8 A against the core's 3e-12 A at 1 ms (14 W0), vdd, vg, rd and m1 2.88e-8 A against 1.1e-11 to 1.6e-11 A at 11 ms (28 W0), vg 4.94e-8 A at 21 ms. No node voltage misses. The core's MOS is within W0 of the fine reference (mos-equivalence.test.ts) and of ngspice (nmos-cs-op 1.7e-7 V).",
  },
  {
    entry: "skeleton/pmos",
    kind: "pmos",
    numbers:
      "R177. As skeleton/nmos at the opposite polarity: classic's settled gate-charge current is 1.0e-7 A on vg, rl and m1 at 1 ms (91 W0; core 5e-12 A), 1.99e-7 A on vg at 11 ms (166 W0; core 0), 1.16e-7 A at 21 ms, where it also moves n1 by 1.16e-4 V (1.16 W0; core 6.5e-9 V).",
  },
  {
    entry: "skeleton/inductor",
    kind: "inductor",
    numbers:
      "P0MAG3 (measured before R175 resolved this ramp; stale, re-measure on promotion), against the R174 exact reference (seriesInductorReference): inside the 1 us rise at 0.99 us l1 2.9383e-4 A against 2.4418e-4 (203 W0, the midpoint step across the ramp), 54 of 120 samples over on the currents and 24 on n1 (21.2 W0 at 10.002 ms); rx.a's net while the switch is open reads -5.08e-5 V on the core against the inductor node's 0.05 V (334 W0 at 18.002 ms), a floating net the reference ties to the node through rx.",
  },
];
