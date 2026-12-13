/**
 * W3-H3 stage 1b: two or more hub rails in ONE component whose rail-coupled
 * partitions are all static run on the core's joint rail solve (they declined
 * -3, "more than one hub rail", before) and agree with classic within W0
 * (R172) at every host step of six cadences: two batteries on one network, a
 * battery beside a limited bench supply held in CC and the same pair with the
 * CC exited (CV), and a cascade (a supply feeding a cell's loaded rail through
 * a tee, an LED on the cell's rail), and two tiny cells draining within the
 * run (their rails follow on rail events). A joint component that needs a closed
 * form or stepped partition declines, naming "W3-H stage 2".
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];

const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Comp =>
  ({ id, kind, pins: pins.map((p) => ({ id: p })), params }) as Comp;
const res = (id: string, r: number): Comp => part(id, "resistor", ["a", "b"], { resistance: r });
const cell = (id: string, v: number, r: number, capacityAh?: number): Comp =>
  part(id, "battery_pack", ["pos", "neg"], capacityAh === undefined ? { voltage: v, internalResistance: r } : { voltage: v, internalResistance: r, capacityAh });
const psu = (id: string, v: number, iLimit: number): Comp => part(id, "bench_psu", ["pos", "neg"], { voltage: v, iLimit });

/** W0: voltages 100 uV + 1e-3 relative; currents 1 nA + 1e-3 relative. */
const w0v = (x: number): number => 1e-4 + 1e-3 * Math.abs(x);
const w0i = (x: number): number => 1e-9 + 1e-3 * Math.abs(x);

/**
 * Two sources `s1`, `s2` on one network: each rail feeds a tee node `m`
 * through its own resistor, `m` has a load to the shared return, and each
 * rail has a load of its own.
 */
const tee = (s1: Comp, s2: Comp, r1: number, r2: number, rm: number, l1: number, l2: number): SimCircuit =>
  ({
    components: [s1, s2, res("r1", r1), res("r2", r2), res("rm", rm), res("l1", l1), res("l2", l2)],
    wires: [
      wire(s1.id, "pos", "r1", "a"),
      wire(s2.id, "pos", "r2", "a"),
      wire("r1", "b", "rm", "a"),
      wire("r2", "b", "rm", "a"),
      wire("rm", "b", s1.id, "neg"),
      wire(s1.id, "neg", s2.id, "neg"),
      wire(s1.id, "pos", "l1", "a"),
      wire("l1", "b", s1.id, "neg"),
      wire(s2.id, "pos", "l2", "a"),
      wire("l2", "b", s2.id, "neg"),
    ],
  }) as SimCircuit;

/** A 12 V supply feeds a 9 V cell's loaded rail through a two-resistor tee; an LED on the cell's rail. */
const cascade: SimCircuit = {
  components: [psu("psu", 12, 0.5), cell("bat", 9, 0.4), res("ra", 150), res("rb", 68), res("rt", 1000), res("rl", 470), res("rled", 680), part("led", "led", ["anode", "cathode"])],
  wires: [
    wire("psu", "pos", "ra", "a"),
    wire("ra", "b", "rb", "a"),
    wire("ra", "b", "rt", "a"),
    wire("rt", "b", "psu", "neg"),
    wire("rb", "b", "bat", "pos"),
    wire("bat", "pos", "rl", "a"),
    wire("rl", "b", "bat", "neg"),
    wire("bat", "pos", "rled", "a"),
    wire("rled", "b", "led", "anode"),
    wire("led", "cathode", "bat", "neg"),
    wire("psu", "neg", "bat", "neg"),
  ],
} as SimCircuit;

/**
 * R174: where classic's step is shown wrong, the reference is classic itself
 * at a fine step (`fine` s, dividing every cadence), and the test also shows
 * classic at the coarsest cadence outside W0 of it.
 */
const BOARDS: { name: string; circuit: SimCircuit; t: number; fine?: number }[] = [
  { name: "two batteries on one network", circuit: tee(cell("bat1", 9, 0.5), cell("bat2", 6, 0.2), 100, 47, 220, 330, 150), t: 5e-3 },
  // CV would source 12/1000 + about (12 - 9)/100 A, past its 10 mA limit: CC.
  { name: "a battery and a 10 mA supply held in CC", circuit: tee(psu("psu", 12, 0.01), cell("bat", 9, 0.3), 100, 10, 330, 1000, 2200), t: 5e-3 },
  // The same pair with a 50 mA limit: the CC entry exits back to CV.
  { name: "a battery and a 50 mA supply, CC exited", circuit: tee(psu("psu", 12, 0.05), cell("bat", 9, 0.3), 100, 10, 330, 1000, 2200), t: 5e-3 },
  { name: "a cascade", circuit: cascade, t: 5e-3 },
  // Tiny cells drain visibly within the run: the joint rails follow their
  // charge on rail events (each RAIL_DRIFT_V of drift). Classic holds a
  // step's charge at its start, an O(h) lag of the EMF (14 mV at 1 ms), so
  // the reference is classic at 1 us (R174).
  { name: "two draining cells on one network", circuit: tee(cell("bat1", 9, 0.5, 1e-5), cell("bat2", 6, 0.2, 2e-5), 100, 47, 220, 330, 150), t: 20e-3, fine: 1e-6 },
];

const CADENCES = [1e-3, 2.5e-4, 1e-4, 3e-5, 1e-5, 7e-6];

beforeAll(async () => {
  await initCore();
});

describe.each(BOARDS)("W3-H3: $name (joint rails, static partitions)", ({ circuit, t, fine }) => {
  it.each(CADENCES)("agrees with classic within W0 at every host step of %s s", (h) => {
    const classic = new SimEngine();
    classic.load(circuit);
    const core = new CoreEngine();
    core.load(circuit);
    const steps = Math.round(t / h);
    const sub = fine === undefined ? 1 : Math.round(h / fine);
    let worst = 0;
    for (let k = 1; k <= steps; k++) {
      for (let j = 0; j < sub; j++) classic.step(fine ?? h);
      core.advance(k * h);
      const [cv, kv] = [classic.getNetV(), core.getNetV()];
      for (const net of Object.keys(cv)) {
        const want = cv[net] ?? Number.NaN;
        const got = kv[net] ?? Number.NaN;
        expect(Math.abs(got - want), `step ${k} net ${net}`).toBeLessThanOrEqual(w0v(want));
        worst = Math.max(worst, Math.abs(got - want));
      }
      const [ci, ki] = [classic.getElementI(), core.getElementI()];
      for (const id of Object.keys(ci)) {
        const want = ci[id] ?? Number.NaN;
        expect(Math.abs((ki[id] ?? Number.NaN) - want), `step ${k} element ${id}`).toBeLessThanOrEqual(w0i(want));
      }
    }
    expect(worst).toBeLessThan(1e-4);
    core.dispose();
  });

  if (fine !== undefined) {
    it("classic at 1 ms is outside W0 of its 1 us reference (R174: shown wrong)", () => {
      const [coarse, ref] = [new SimEngine(), new SimEngine()];
      coarse.load(circuit);
      ref.load(circuit);
      let worst = 0;
      for (let k = 1; k <= Math.round(t / 1e-3); k++) {
        coarse.step(1e-3);
        for (let j = 0; j < Math.round(1e-3 / fine); j++) ref.step(fine);
        const [cv, rv] = [coarse.getNetV(), ref.getNetV()];
        for (const net of Object.keys(rv)) worst = Math.max(worst, Math.abs((cv[net] ?? Number.NaN) - (rv[net] ?? 0)) / w0v(rv[net] ?? 0));
      }
      expect(worst).toBeGreaterThan(1);
    });
  }
});

describe("W3-H3: joint rails that need stage 2 decline", () => {
  it("a capacitor on a joint component's tee names W3-H stage 2", () => {
    const c = tee(cell("bat1", 9, 0.5), cell("bat2", 6, 0.2), 100, 47, 220, 330, 150);
    c.components.push(part("cm", "capacitor", ["a", "b"], { capacitance: 10e-6 }));
    c.wires.push(wire("r1", "b", "cm", "a"), wire("cm", "b", "bat1", "neg"));
    const core = new CoreEngine();
    expect(() => core.load(c)).toThrow(/W3-H stage 2/);
    core.dispose();
  });
});
