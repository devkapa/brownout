/**
 * W3-T3: the `pmos` has no portable classic suite case (its only engine
 * mentions are the passive lab fixture, whose other kinds keep it not-yet),
 * and gate 1's coverage floor needs one for every kind the core implements,
 * as bjt-family-supplemental.test.ts did for the PNP. These cases hold each
 * engine to classic's level-1 law written out from w3-classic-semantics.md 4.2
 * (the three regions with the lambda multiplier, the reverse law unused here,
 * the body diode anchored at 1 A at bodyDiodeVf 0.7 V at 25 C, the 1e-12 S
 * node shunt), so the same file runs on classic in `pnpm test` and on the
 * core in the core-suites project.
 */
import { describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type SimComponent = SimCircuit["components"][number];

const MODEL = { vto: 0.7, k: 0.02, lambda: 0.02, bodyDiodeVf: 0.7 };
const VT = 8.617333262145e-5 * 298.15;
const IS = Math.exp(-MODEL.bodyDiodeVf / VT);

/** Section 4.2 in the device's own polarity, vDS >= 0. */
function level1(vgs: number, vds: number): number {
  const vov = vgs - MODEL.vto;
  if (vov <= 0) return 0;
  const m = 1 + MODEL.lambda * vds;
  return vds < vov ? MODEL.k * (2 * vov * vds - vds * vds) * m : MODEL.k * vov * vov * m;
}

/** The current into a PMOS drain: the channel (vSD >= 0) and the body diode (anode D, cathode S). */
function pmosDrainCurrent(vd: number, vg: number, vs: number): number {
  const vbd = vd - vs;
  return -level1(vs - vg, vs - vd) + IS * (Math.exp(Math.min(vbd, 40 * VT) / VT) - 1);
}

const source = (id: string, voltage: number): SimComponent => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } });
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

/**
 * A PMOS's source on a 5 V rail, its gate forced to `vg`, its drain through
 * `load` ohms to ground (`load` 0: the drain forced to `vd`).
 */
function highSide(vg: number, load: number, vd = 0): SimCircuit {
  const components: SimComponent[] = [source("rail", 5), source("gate", vg), { id: "m", kind: "pmos", pins: [{ id: "d" }, { id: "g" }, { id: "s" }], params: { ...MODEL } }];
  const wires = [wire("rail", "pos", "m", "s"), wire("gate", "pos", "m", "g"), wire("gate", "neg", "rail", "neg")];
  if (load > 0) {
    components.push({ id: "rl", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: load } });
    wires.push(wire("m", "d", "rl", "a"), wire("rl", "b", "rail", "neg"));
  } else {
    components.push(source("drain", vd));
    wires.push(wire("drain", "pos", "m", "d"), wire("drain", "neg", "rail", "neg"));
  }
  return { components, wires, environment: { temperatureC: 25 } };
}

function run(c: SimCircuit): { drain: number; current: number } {
  const engine = new SimEngine();
  engine.load(c);
  for (let k = 0; k < 5; k++) engine.step(1e-4);
  const net = engine.nets.find((n) => n.pins.some(([id, pin]) => id === "m" && pin === "d"))!;
  return { drain: engine.getNetV()[net.id]!, current: engine.getElementI().m! };
}

describe("pmos on a rail (W3-T3 supplemental)", () => {
  it("pmos with its drain forced to ground reads the saturation law with lambda, negative (leaving the drain)", () => {
    const { current } = run(highSide(2, 0, 0));
    const want = pmosDrainCurrent(0, 2, 5);
    expect(want).toBeLessThan(-0.1);
    expect(Math.abs(current - want)).toBeLessThanOrEqual(1e-12 * Math.abs(want) + 1e-15);
  });

  it("pmos with its gate at the rail is cut off: only the reverse body diode's Is reaches the drain", () => {
    const { current } = run(highSide(5, 0, 0));
    expect(Math.abs(current - pmosDrainCurrent(0, 5, 5))).toBeLessThanOrEqual(1e-15);
    expect(Math.abs(current)).toBeLessThan(2e-12);
  });

  it("pmos body diode conducts 1 A into the drain held 0.7 V above the source", () => {
    const { current } = run(highSide(5, 0, 5.7));
    expect(Math.abs(current - 1)).toBeLessThanOrEqual(1e-9);
  });

  it("pmos sourcing a 1 kohm drain load sits on the node's KCL, -Id(v) = v / R + 1e-12 v, by bisection", () => {
    const { drain, current } = run(highSide(2, 1000));
    let lo = 0;
    let hi = 5;
    for (let k = 0; k < 200; k++) {
      const mid = (lo + hi) / 2;
      if (-pmosDrainCurrent(mid, 2, 5) - mid / 1000 - 1e-12 * mid > 0) lo = mid;
      else hi = mid;
    }
    const v = (lo + hi) / 2;
    expect(v).toBeGreaterThan(4.9);
    expect(Math.abs(drain - v)).toBeLessThanOrEqual(1e-7);
    expect(Math.abs(current - pmosDrainCurrent(v, 2, 5))).toBeLessThanOrEqual(2e-8);
  });
});
