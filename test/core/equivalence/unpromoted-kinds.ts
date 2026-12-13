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
  // W3-D1, W3-D1b. R174 (2026-12-13) judges the diode skeleton against its fine reference, not classic (fine-reference.ts),
  // and promotes the diode once the core is within W0 of it everywhere; the core is not yet (the skeleton/diode row).
  {
    kind: "diode",
    ruling: "R174",
    reason:
      "Implemented by W3-D1 on the LED junction path (R120). Judged against the fine reference under R174: the node voltage holds W0 through every knee, but on the harness's stops the junction and capacitor currents do not (skeleton/diode row), so it is not promoted.",
  },
  {
    kind: "schottky_diode",
    ruling: "R174",
    reason:
      "Implemented by W3-D1 on the diode's path, its skeleton passing against classic (4.5e-15 V); it shares the diode's code and law, so it waits for the diode's R174 promotion.",
  },
  // W3-T1: the BJTs, the device kernel's first catalog kinds. Every sample of their checks is within W0 of its reference
  // (the six-cadence fixtures against the fine reference, the ngspice stage, the skeletons against classic), but classic's
  // `transistor_overcurrent` warning (w3-classic-semantics.md 3.7) has no Rust producer yet, so a promoted BJT board would
  // lose a warning classic gives: promotion waits for it.
  {
    kind: "bjt_npn",
    ruling: "R174",
    reason:
      "Implemented by W3-T1 on the device kernel (R120). Within W0 of the fine reference at every host step of six cadences (bjt-equivalence.test.ts, worst 0.95 W0), of ngspice on the common-emitter stage (.op 1.1e-5 V, .tran 0.014 % of swing) and of classic on fixture 127; transistor_overcurrent has its Rust producer since W3-T2c (records match classic, transistor-overcurrent.test.ts). Not promoted: it goes with bjt_pnp, whose saturated switch leaves a KCL residual in the core's solve (synthetic/128 row), a solver defect that grows with node potential and is not shown absent for the NPN.",
  },
  {
    kind: "bjt_pnp",
    ruling: "R174",
    reason:
      "Implemented by W3-T1 with bjt_npn's law at the opposite polarity; within W0 of the fine reference at six cadences (worst 0.28 W0), and its overcurrent warning matches classic's (W3-T2c). Not promoted: fixture 128's saturated high-side switch is 7.1 W0 off classic on its collector current (synthetic/128 row).",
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
];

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
  // W3-T2c: fixture 128's saturated PNP (its sidecar holds the open item).
  {
    entry: "synthetic/128-bjt-pnp-switch-and-ce-stage",
    kind: "bjt_pnp",
    numbers:
      "7.5 and 15 ms, q1 saturated: elementI.q1 core -1.19897e-2 A, classic -1.19045e-2 A (8.5e-5 A, 7.1 W0); elementI.vcc -1.39622e-2 against -1.38761e-2 A. At the core's voltages the law gives 1.19897e-2 A where rc carries 1.19043e-2 A (an 85 uA KCL residual); classic's voltages satisfy it.",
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
    entry: "skeleton/diode",
    kind: "diode",
    numbers:
      "R174, judged against the fine reference (fine-reference.ts: trapezoid with Newton at 10 ns and 5 ns, agreeing within 0.1 W0, on the law written out and the catalog capacitor's 1 ohm ESR and 10 Mohm leakage). W3-D1's 106 W0 at the 57 us knee was the earlier truth's, which left out the ESR: with it the core's d1.k is within 0.124 W0 at all 2170 samples of a 2 us probe grid (ship-logs/w3d1/skel-diode-truth-esr.log). On the harness's own 120 stops the core is still off it: n1 1.35 W0 at 11 ms (the 220 ohm decay), d1 3.4 W0 at 16.1 ms (end of a rise), r1 9.6, c1 16.9 and rx/sx 15.9 W0 at 12.0 ms (sub-mA currents against amps' 1 nA floor); 93 core samples over W0. Classic, recorded: n1 1102 W0, d1 623 W0, c1 262601 W0.",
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
