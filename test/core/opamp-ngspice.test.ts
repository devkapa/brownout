/**
 * W3-O4: the op-amps on the core against ngspice. Classic's law (AR:75-280, its pole and slew on a pole node; w3o
 * NOTES "Classic's op-amp law") written as ngspice behavioural sources (test/fixtures/ngspice/opamp-macro.json holds
 * every deck, ngspice-47; generator ship-logs/w3o/ngspice/gen-opamp-ngspice.py). Each deck's circuit is built here on
 * the core: the `.op` cases settled 10 ms on a resistive board must be within W0 (R172: 100 uV + 1e-3 |v|; 1 nA + 1e-3
 * |i|) of the deck at OUT, IN- and the supply current; the `.tran` cases (a square input through 50 ohm, half period
 * `halfPeriodS`) are sampled on the deck's 2 us grid and their RMS error on OUT must stay under 1 % of the swing.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");
interface Case {
  family: "lm358" | "mcp6002" | "lm386";
  analysis: "op" | "tran";
  op?: { out: number; inm: number; I_vcc: number };
  tran?: { t: number[]; out: number[]; I_vcc: number[] };
}
const fixture = JSON.parse(fs.readFileSync(path.join(ROOT, "test/fixtures/ngspice/opamp-macro.json"), "utf8")) as {
  halfPeriodS: number;
  cases: Record<string, Case>;
};
const HALF = fixture.halfPeriodS;

const w0v = (v: number) => 1e-4 + 1e-3 * Math.abs(v);
const w0i = (i: number) => 1e-9 + 1e-3 * Math.abs(i);

type Comp = SimCircuit["components"][number];
const vsrc = (id: string, voltage: number): Comp => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } }) as Comp;
const res = (id: string, resistance: number): Comp => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } }) as Comp;
/** The deck's `pulse(hi lo HALF 1n 1n HALF-1n 2 HALF)` behind `rsrc` 50 ohm. */
const square = (hi: number, lo: number): Comp =>
  ({ id: "vin", kind: "pulse_source", pins: [{ id: "pos" }, { id: "neg" }], params: { v1: hi, v2: lo, td: HALF, tr: 1e-9, tf: 1e-9, pw: HALF - 1e-9, per: 2 * HALF } }) as Comp;
const amp = (kind: string, params: Record<string, number> = {}): Comp =>
  ({ id: "oa", kind, pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })), params }) as Comp;

/** Nets by name, each a list of `component.pin`; "gnd" is the datum. */
function board(parts: Comp[], nets: Record<string, string[]>): SimCircuit {
  const wires: SimCircuit["wires"] = [];
  for (const pins of Object.values(nets)) {
    for (let k = 1; k < pins.length; k++) {
      const [a, ap] = pins[0]!.split(".");
      const [b, bp] = pins[k]!.split(".");
      wires.push({ from_component: a!, from_pin: ap!, to_component: b!, to_pin: bp! } as SimCircuit["wires"][number]);
    }
  }
  return { components: parts, wires } as SimCircuit;
}

/** The dual's unit 1 pins (OUT1 1, IN1- 2, IN1+ 3, GND 4, VCC 8) or the lm386's (OUT 5, IN- 2, IN+ 3, GND 4, VS 6). */
const pinsOf = (family: string) => (family === "lm386" ? { out: "oa.5", inm: "oa.2", inp: "oa.3", gnd: "oa.4", vcc: "oa.6" } : { out: "oa.1", inm: "oa.2", inp: "oa.3", gnd: "oa.4", vcc: "oa.8" });

/** Each deck's circuit (gen-opamp-ngspice.py CASES), on the core. */
function circuitOf(name: string): SimCircuit {
  const fam = fixture.cases[name]!.family;
  const p = pinsOf(fam);
  const supply = (v: number) => [vsrc("vcc", v)];
  const rail = (extra: Record<string, string[]>, gndPins: string[] = []) => ({ vcc: ["vcc.pos", p.vcc], gnd: ["vcc.neg", p.gnd, ...gndPins], ...extra });
  const sq = (hi: number, lo: number) => [square(hi, lo), res("rsrc", 50)];
  const sqNets = { in0: ["vin.pos", "rsrc.a"], inp: ["rsrc.b", p.inp] };
  switch (name) {
    case "mcp6002-noninv-x2":
    case "mcp6002-clip":
      return board([...supply(5), vsrc("vin", name === "mcp6002-clip" ? 3 : 0.5), res("rg", 1e4), res("rf", 1e4), amp("mcp6002")], rail({ inp: ["vin.pos", p.inp], inm: [p.inm, "rg.a", "rf.b"], out: [p.out, "rf.a"] }, ["vin.neg", "rg.b"]));
    case "lm386-x20":
    case "lm386-rail":
      return board([...supply(5), vsrc("vin", name === "lm386-rail" ? 0.2 : 0.05), res("rl", 1e4), amp("lm386", { gain: 20 })], rail({ inp: ["vin.pos", p.inp], out: [p.out, "rl.a"] }, ["vin.neg", p.inm, "rl.b"]));
    case "lm358-inverting":
      return board([...supply(5), vsrc("vin", 1), vsrc("vref", 2.5), res("rin", 1e4), res("rf", 5e3), amp("lm358")], rail({ in0: ["vin.pos", "rin.a"], inp: ["vref.pos", p.inp], inm: [p.inm, "rin.b", "rf.b"], out: [p.out, "rf.a"] }, ["vin.neg", "vref.neg"]));
    case "mcp6002-slew":
      return board([...supply(6), ...sq(4, 1), amp("mcp6002")], rail({ ...sqNets, out: [p.out, p.inm] }, ["vin.neg"]));
    case "lm386-step":
      return board([...supply(9), ...sq(0.05, 0), res("rl", 1e4), amp("lm386", { gain: 20 })], rail({ ...sqNets, out: [p.out, "rl.a"] }, ["vin.neg", p.inm, "rl.b"]));
    case "lm358-pole-x100":
      return board([...supply(12), ...sq(0.02, 0.01), res("r1", 1e3), res("rf", 99e3), amp("lm358")], rail({ ...sqNets, inm: [p.inm, "r1.a", "rf.b"], out: [p.out, "rf.a"] }, ["vin.neg", "r1.b"]));
    case "lm358-rail-clamp":
      return board([...supply(5), ...sq(4.5, 1), amp("lm358")], rail({ ...sqNets, out: [p.out, p.inm] }, ["vin.neg"]));
    default:
      throw new Error(`no circuit for deck ${name}`);
  }
}

function runner(circuit: SimCircuit): HeadlessRunner {
  const r = new HeadlessRunner({ engine: "core", coreSupportedKinds: new Set(["ground", "voltage_source", "pulse_source", "resistor", "lm358", "mcp6002", "lm386"]) });
  r.load(circuit);
  expect(r.activeEngine).toBe("core");
  return r;
}

beforeAll(async () => {
  await initCore();
});

describe("op-amps on the core against ngspice B-source decks of classic's law", () => {
  it("holds every deck of gen-opamp-ngspice.py, five .op and four .tran", () => {
    const kinds = Object.values(fixture.cases).map((c) => c.analysis);
    expect([kinds.filter((k) => k === "op").length, kinds.filter((k) => k === "tran").length]).toEqual([5, 4]);
  });

  for (const [name, c] of Object.entries(fixture.cases).filter(([, c]) => c.analysis === "op")) {
    it(`${name}: within W0 of ngspice's .op at OUT, IN- and the supply current`, () => {
      const r = runner(circuitOf(name));
      r.run({ durationS: 0.01 });
      const p = pinsOf(c.family);
      const v = r.readout.getNetV();
      const node = (pin: string) => v[r.netIdFor(...(pin.split(".") as [string, string]))!]!;
      const want = c.op!;
      const iVcc = r.readout.getElementI().vcc!;
      const errors = {
        out: Math.abs(node(p.out) - want.out) / w0v(want.out),
        inm: Math.abs(node(p.inm) - want.inm) / w0v(want.inm),
        I_vcc: Math.abs(iVcc - want.I_vcc) / w0i(want.I_vcc),
      };
      for (const [k, e] of Object.entries(errors)) expect(e, `${name} ${k} in W0 (${JSON.stringify(errors)})`).toBeLessThanOrEqual(1);
    });
  }

  for (const [name, c] of Object.entries(fixture.cases).filter(([, c]) => c.analysis === "tran")) {
    it(`${name}: OUT within 1 % RMS of its swing against ngspice's .tran`, () => {
      const r = runner(circuitOf(name));
      const p = pinsOf(c.family);
      const want = c.tran!;
      let sq = 0;
      want.t.forEach((t, k) => {
        if (t > 0) r.run({ durationS: t - r.simTime });
        const got = r.readout.getNetV()[r.netIdFor(...(p.out.split(".") as [string, string]))!]!;
        sq += (got - want.out[k]!) ** 2;
      });
      const rms = Math.sqrt(sq / want.t.length);
      const swing = Math.max(...want.out) - Math.min(...want.out);
      expect(rms / swing, `${name}: OUT RMS ${rms.toExponential(3)} V of a ${swing.toFixed(4)} V swing`).toBeLessThan(0.01);
    });
  }
});
