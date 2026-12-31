/** What makes classic, with the 555's divider drawn on the board, a reference (ne555-ladder.ts). */

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../../src/core/engine.js";
import { initCore } from "../../../src/core/wasm.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { SimEngine } from "../../../src/sim/engine/sim-engine.js";
import { buildNets } from "../../../src/sim/engine/graph.js";
import { withNe555Ladder } from "./ne555-ladder.js";

const FIXTURES = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../../fixtures");
const boards = ["core", "circuits", "embedded"].flatMap((dir) =>
  fs.readdirSync(path.join(FIXTURES, dir)).filter((f) => f.endsWith(".sim.json"))
    .map((f) => [f, JSON.parse(fs.readFileSync(path.join(FIXTURES, dir, f), "utf8")) as SimCircuit] as const))
  .filter(([, c]) => c.components.some((x) => x.kind === "ne555"));

const board = (ctl: SimCircuit["components"], wires: SimCircuit["wires"]): SimCircuit => ({
  components: [
    { id: "v", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } },
    { id: "t", kind: "ne555", pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })), params: {} }, ...ctl],
  wires: [{ from_component: "t", from_pin: "8", to_component: "v", to_pin: "pos" }, { from_component: "t", from_pin: "1", to_component: "v", to_pin: "neg" },
    { from_component: "t", from_pin: "4", to_component: "v", to_pin: "pos" }, ...wires],
});
const to = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const r = { id: "x", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } };
const c = { id: "x", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 1e-8 } };

beforeAll(async () => {
  await initCore();
});

describe("classic beside the 555's divider", () => {
  it("classic's own CTL pin neither drives nor loads the node: the drawn divider alone sets it", () => {
    const e = new SimEngine();
    e.load(withNe555Ladder(board([], [])));
    e.step(1e-6);
    expect(Math.abs(e.getNetV()[e.getNetIdForPin("t", "5")!]! - 10 / 3)).toBeLessThan(1e-6);
  });
  it("takes an open CTL and a bypass capacitor, and refuses whatever moves CTL off two thirds", () => {
    expect(withNe555Ladder(board([c], [to("x", "a", "t", "5"), to("x", "b", "t", "1")])).components).toHaveLength(5);
    expect(() => withNe555Ladder(board([r], [to("x", "a", "t", "5"), to("x", "b", "t", "1")]))).toThrow(/no reference/);
    expect(() => withNe555Ladder(board([c], [to("x", "a", "t", "5"), to("x", "b", "t", "3")]))).toThrow(/no reference/);
    expect(() => withNe555Ladder(board([], [to("t", "5", "t", "1")]))).toThrow(/no reference/);
  });
  it.each(boards)("%s: no 555 switches before its bypass capacitor has charged", (_, circuit) => {
    withNe555Ladder(circuit);
    // The capacitors on the 555s' own CTL nets, whatever their value.
    const onCtl = new Set(buildNets(circuit).filter((net) => net.pins.some(([id, pin]) => pin === "5" && circuit.components.some((x) => x.id === id && x.kind === "ne555"))).flatMap((net) => net.pins.map(([id]) => id)));
    const cap = Math.max(0, ...circuit.components.filter((x) => x.kind === "capacitor" && onCtl.has(x.id)).map((x) => Number(x.params.capacitance)));
    const engine = new CoreEngine();
    try {
      engine.load(circuit);
      engine.enableTrace(true);
      const first = engine.readTrace().length;
      engine.advance(14 * (10_000 / 3) * cap); // e^-14 of CTL left: under 3 uV
      const keys = new Set(circuit.components.filter((x) => x.kind === "ne555").map((x) => x.id));
      // A 555 on a rail that rises (the battery boards) powers up with OUT high on the way: no comparator switched.
      expect(engine.readTrace().slice(first).filter((e) => keys.has(e.key) && e.t > 0 && e.value !== 1)).toEqual([]);
    } finally {
      engine.dispose();
    }
  });
});
