/**
 * W3-C2: the tl431 on the core against ngspice. Classic's law (tl431Model, SC:1042-1164) written as an ngspice
 * behavioural current source (test/fixtures/ngspice/tl431-shunt-op.json holds the deck and its `.op` at 12, 9 and
 * 15 V, ngspice-47); the circuit is fixture 127's: a 10k/10k-programmed regulator (u1) and a 2.5 V regulator with REF
 * tied to the cathode (u2), each through 1 kohm. The core, settled 10 ms on a resistive board (no state), must be within
 * W0 (R172: 100 uV + 1e-3 |v|; 1 nA + 1e-3 |i|) of the deck at every node and for both published currents.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");
const reference = JSON.parse(fs.readFileSync(path.join(ROOT, "test/fixtures/ngspice/tl431-shunt-op.json"), "utf8")) as {
  op: Record<string, Record<string, number>>;
};
const board = JSON.parse(fs.readFileSync(path.join(ROOT, "test/fixtures/core/127-tl431-shunt-regulators.sim.json"), "utf8")) as SimCircuit;

const w0v = (v: number) => 1e-4 + 1e-3 * Math.abs(v);
const w0i = (i: number) => 1e-9 + 1e-3 * Math.abs(i);

beforeAll(async () => {
  await initCore();
});

describe("tl431 on the core against an ngspice B-source deck of classic's law", () => {
  for (const supply of ["12", "9", "15"]) {
    it(`within W0 of ngspice's .op at ${supply} V (both regulators, nodes and I_ka)`, () => {
      const circuit = structuredClone(board);
      circuit.components.find((c) => c.id === "vs")!.params.voltage = Number(supply);
      const runner = new HeadlessRunner({ engine: "core", coreSupportedKinds: new Set(["ground", "voltage_source", "resistor", "tl431"]) });
      runner.load(circuit);
      expect(runner.activeEngine).toBe("core");
      runner.run({ durationS: 0.01 });
      const v = runner.readout.getNetV();
      const i = runner.readout.getElementI();
      const node = (id: string, pin: string) => v[runner.netIdFor(id, pin)!]!;
      const want = reference.op[supply]!;
      const errors = {
        "u1.cathode": Math.abs(node("u1", "cathode") - want["u1.cathode"]!) / w0v(want["u1.cathode"]!),
        "u1.ref": Math.abs(node("u1", "ref") - want["u1.ref"]!) / w0v(want["u1.ref"]!),
        "u2.cathode": Math.abs(node("u2", "cathode") - want["u2.cathode"]!) / w0v(want["u2.cathode"]!),
        I_u1: Math.abs(i.u1! - want.I_u1!) / w0i(want.I_u1!),
        I_u2: Math.abs(i.u2! - want.I_u2!) / w0i(want.I_u2!),
      };
      for (const [name, e] of Object.entries(errors)) expect(e, `${name} at ${supply} V, in W0`).toBeLessThanOrEqual(1);
    });
  }
});
