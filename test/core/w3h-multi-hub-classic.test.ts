/**
 * W3-H H1: hub rails in separate sections run on the core (they declined -3,
 * "more than one hub rail", before) and agree with classic within W0 (R172)
 * at every host step of six cadences: two batteries, and two current-limited
 * bench supplies through their CC exits. Neither board has a ground part, so
 * both sections are anchored (the compiler's section anchors).
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];

const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Comp =>
  ({ id, kind, pins: pins.map((p) => ({ id: p })), params }) as Comp;

/** W0: voltages 100 uV + 1e-3 relative; currents 1 nA + 1e-3 relative. */
const w0v = (x: number): number => 1e-4 + 1e-3 * Math.abs(x);
const w0i = (x: number): number => 1e-9 + 1e-3 * Math.abs(x);

/** One section: `src` into a series RC and a resistive load. */
const section = (tag: string, src: Comp, r: number, c: number, load: number) => ({
  components: [src, part(`${tag}r`, "resistor", ["a", "b"], { resistance: r }), part(`${tag}c`, "capacitor", ["a", "b"], { capacitance: c }), part(`${tag}l`, "resistor", ["a", "b"], { resistance: load })],
  wires: [
    wire(src.id, "pos", `${tag}r`, "a"),
    wire(`${tag}r`, "b", `${tag}c`, "a"),
    wire(`${tag}c`, "b", src.id, "neg"),
    wire(src.id, "pos", `${tag}l`, "a"),
    wire(`${tag}l`, "b", src.id, "neg"),
  ],
});

const join = (...parts: { components: Comp[]; wires: SimCircuit["wires"] }[]): SimCircuit =>
  ({ components: parts.flatMap((p) => p.components), wires: parts.flatMap((p) => p.wires) }) as SimCircuit;

const BOARDS: { name: string; circuit: SimCircuit; t: number }[] = [
  {
    name: "two batteries",
    circuit: join(
      section("a", part("bat1", "battery_pack", ["pos", "neg"], { voltage: 9, internalResistance: 0.5 }), 1000, 10e-6, 330),
      section("b", part("bat2", "battery_pack", ["pos", "neg"], { voltage: 5, internalResistance: 0.2 }), 470, 22e-6, 100),
    ),
    t: 6e-3,
  },
  {
    name: "two limited bench supplies",
    circuit: join(
      section("a", part("psu1", "bench_psu", ["pos", "neg"], { voltage: 5, iLimit: 0.01 }), 100, 100e-6, 2000),
      section("b", part("psu2", "bench_psu", ["pos", "neg"], { voltage: 12, iLimit: 0.02 }), 220, 47e-6, 5000),
    ),
    t: 60e-3,
  },
];

const CADENCES = [1e-3, 2.5e-4, 1e-4, 3e-5, 1e-5, 7e-6];

beforeAll(async () => {
  await initCore();
});

describe.each(BOARDS)("W3-H H1: $name in separate sections", ({ circuit, t }) => {
  it.each(CADENCES)("agrees with classic within W0 at every host step of %s s", (h) => {
    const classic = new SimEngine();
    classic.load(circuit);
    const core = new CoreEngine();
    core.load(circuit);
    const steps = Math.round(t / h);
    let worst = 0;
    for (let k = 1; k <= steps; k++) {
      classic.step(h);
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
});
