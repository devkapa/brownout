/**
 * W3-T1: the `bjt_pnp` has no portable classic suite case (its only engine
 * mentions are the passive lab fixture, whose other kinds keep it not-yet), and
 * gate 1's coverage floor needs one for every kind the core implements, as
 * diode-family-supplemental.test.ts did for the Schottky. These cases hold
 * each engine to classic's law written out from w3-classic-semantics.md 3.2
 * (transport Ebers-Moll, the forward Early multiplier, Is at 25 C, no GMIN,
 * the 1e-12 S node shunt), so the same file runs on classic in `pnpm test` and
 * on the core in the core-suites project.
 */
import { describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type SimComponent = SimCircuit["components"][number];

const MODEL = { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 100 };

/** Section 3.2 at 25 C: the current into the collector, polarity `pol`. */
function collectorCurrent(pol: number, vc: number, vb: number, ve: number): number {
  const vt = 8.617333262145e-5 * 298.15;
  const x = (v: number) => Math.exp(Math.min(v, 40 * vt) / vt) - 1;
  const iF = MODEL.Is * x(pol * (vb - ve));
  const iR = MODEL.Is * x(pol * (vb - vc));
  const early = Math.max(0, 1 + (pol * (vc - ve)) / MODEL.earlyVoltage);
  return pol * (iF * early - iR * (1 + 1 / MODEL.betaR));
}

const source = (id: string, voltage: number): SimComponent => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } });
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

/**
 * A PNP's emitter on a 5 V rail, its base forced `vbe` below it, its collector
 * through `load` ohms to ground (`load` 0: the collector forced to ground).
 */
function railStage(vbe: number, load: number): SimCircuit {
  const components: SimComponent[] = [source("rail", 5), source("bias", 5 - vbe), { id: "q", kind: "bjt_pnp", pins: [{ id: "c" }, { id: "b" }, { id: "e" }], params: { ...MODEL } }];
  const wires = [wire("rail", "pos", "q", "e"), wire("bias", "pos", "q", "b"), wire("bias", "neg", "rail", "neg")];
  if (load > 0) {
    components.push({ id: "rl", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: load } });
    wires.push(wire("q", "c", "rl", "a"), wire("rl", "b", "rail", "neg"));
  } else {
    wires.push(wire("q", "c", "rail", "neg"));
  }
  return { components, wires, environment: { temperatureC: 25 } };
}

function run(c: SimCircuit): { collector: number; current: number } {
  const engine = new SimEngine();
  engine.load(c);
  for (let k = 0; k < 5; k++) engine.step(1e-4);
  const net = engine.nets.find((n) => n.pins.some(([id, pin]) => id === "q" && pin === "c"))!;
  return { collector: engine.getNetV()[net.id]!, current: engine.getElementI().q! };
}

describe("bjt_pnp on a rail (W3-T1 supplemental)", () => {
  it("bjt_pnp with its collector forced to ground reads the forward-active law, negative (leaving the collector)", () => {
    const { current } = run(railStage(0.62, 0));
    const want = collectorCurrent(-1, 0, 4.38, 5);
    expect(want).toBeLessThan(-1e-5);
    expect(Math.abs(current - want)).toBeLessThanOrEqual(1e-12 * Math.abs(want) + 1e-18);
  });

  it("bjt_pnp sourcing a 1 kohm collector load sits on the node's KCL, -Ic(v) = v / R + 1e-12 v, by bisection", () => {
    const { collector, current } = run(railStage(0.62, 1000));
    let lo = 0;
    let hi = 5;
    for (let k = 0; k < 200; k++) {
      const mid = (lo + hi) / 2;
      if (-collectorCurrent(-1, mid, 4.38, 5) - mid / 1000 - 1e-12 * mid > 0) lo = mid;
      else hi = mid;
    }
    const v = (lo + hi) / 2;
    expect(Math.abs(collector - v)).toBeLessThanOrEqual(1e-7);
    expect(Math.abs(current - collectorCurrent(-1, v, 4.38, 5))).toBeLessThanOrEqual(2e-8);
  });
});
