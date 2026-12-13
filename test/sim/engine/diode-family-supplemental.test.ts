/**
 * W3-D1: the `schottky_diode` has no classic suite case at all (its only test
 * mention is the equivalence skeleton), and gate 1's coverage floor needs a
 * portable case for every kind the core implements, as W1f's
 * waveform-sources-supplemental.test.ts did for clock_gen. These cases build
 * the diode and the Schottky on a resistor and hold each engine to an
 * independent bisection of the node's KCL under classic's own law
 * (w3-classic-semantics.md 2.1.2: vf at iRated, n, the guarded Shockley law,
 * the 1e-12 S junction GMIN and 1e-12 S node shunt), so the same file runs on
 * classic in `pnpm test` and on the core in the core-suites project.
 */
import { describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type SimComponent = SimCircuit["components"][number];

/** 100 nV and 20 nA, led_tests.rs's bounds for a polished static junction solve. */
const VOLTS_TOLERANCE = 1e-7;
const AMPS_TOLERANCE = 2e-8;

function circuit(kind: "diode" | "schottky_diode", supply: number, params: Record<string, number>): SimCircuit {
  const components: SimComponent[] = [
    { id: "src", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: supply } },
    { id: "r", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } },
    { id: "d", kind, pins: [{ id: "a" }, { id: "k" }], params },
  ];
  return {
    components,
    wires: [
      { from_component: "src", from_pin: "pos", to_component: "r", to_pin: "a" },
      { from_component: "r", from_pin: "b", to_component: "d", to_pin: "a" },
      { from_component: "d", from_pin: "k", to_component: "src", to_pin: "neg" },
    ],
    environment: { temperatureC: 25 },
  };
}

/** The law at 25 C from the spec's formulas, and the anode by bisection on `(V - v)/R = I(v) + 2e-12 v`. */
function expected(vf: number, iRated: number, supply: number): { anode: number; current: number } {
  const vtn = 8.617333262145e-5 * 298.15;
  const is = iRated * Math.exp(-vf / vtn);
  const vsat = Math.min(Math.max(40 * vtn, vf + 5 * vtn), 80 * vtn);
  const law = (v: number): number => {
    const c = Math.min(v, vsat);
    return is * (Math.exp(c / vtn) - 1) + ((is * Math.exp(c / vtn)) / vtn) * Math.max(0, v - vsat);
  };
  let lo = Math.min(supply, 0) - 1;
  let hi = Math.max(supply, 0) + 1;
  for (let k = 0; k < 200; k++) {
    const mid = (lo + hi) / 2;
    if ((supply - mid) / 1000 - law(mid) - 2e-12 * mid > 0) lo = mid;
    else hi = mid;
  }
  const anode = (lo + hi) / 2;
  return { anode, current: law(anode) };
}

function solve(c: SimCircuit): { anode: number; current: number } {
  const engine = new SimEngine();
  engine.load(c);
  for (let k = 0; k < 5; k++) engine.step(1e-4);
  const net = engine.nets.find((n) => n.pins.some(([id, pin]) => id === "d" && pin === "a"))!;
  return { anode: engine.getNetV()[net.id]!, current: engine.getElementI().d! };
}

describe("diode family on a resistor (W3-D1 supplemental)", () => {
  for (const [kind, vf] of [["schottky_diode", 0.3], ["diode", 0.7]] as const) {
    it(`${kind} forward at 5 V through 1 kohm matches the law's operating point`, () => {
      const got = solve(circuit(kind, 5, { vf, iRated: 1, n: 1 }));
      const want = expected(vf, 1, 5);
      expect(Math.abs(got.anode - want.anode)).toBeLessThanOrEqual(VOLTS_TOLERANCE);
      expect(Math.abs(got.current - want.current)).toBeLessThanOrEqual(AMPS_TOLERANCE);
    });

    it(`${kind} reverse at -3 V blocks: elementI is -Is, GMIN excluded`, () => {
      const got = solve(circuit(kind, -3, { vf, iRated: 1, n: 1 }));
      const is = Math.exp(-vf / (8.617333262145e-5 * 298.15));
      // The Schottky's Is (8.5 uA) lifts the anode 8.5 mV off the rail through the 1 kohm.
      expect(Math.abs(got.anode - expected(vf, 1, -3).anode)).toBeLessThanOrEqual(VOLTS_TOLERANCE);
      expect(Math.abs(got.current + is)).toBeLessThanOrEqual(1e-15 + 1e-9 * is);
    });
  }
});
