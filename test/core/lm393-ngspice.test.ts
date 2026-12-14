/**
 * W3-C3: the lm393 on the core against ngspice. Classic's comparator law (lm393Model, AR:1176-1275; _icPowerInfo
 * SE:6960-7016) written as an ngspice behavioural current source, R_out = max(50, min(1000, vS / (4 io_max))) from OUT1
 * to GND while unit 1 sinks, its +-1 mV band an ngspice switch (VT 0, VH 1 mV) on a 0/1 state node
 * (test/fixtures/ngspice/lm393-schmitt-tran.json holds the deck and its .tran, ngspice-47, on a 2 us grid offset by
 * 1 us: on the unshifted grid one sample sat 4.6 ns past the fourth edge, where ngspice's switch, stepped at 0.1 us,
 * fires 82 ns late, so that sample alone read the other regime, 3.5 V on OUT1, 3 % RMS). The board
 * is the Schmitt relaxation oscillator of core/src/solve/w3c_tests.rs (schmitt_board): 5 V; pull-up 10k to OUT1;
 * 10k/10k divider to IN1+ with 100k feedback from OUT1; 100k from OUT1 to IN1- and 10 nF from IN1- to ground.
 * The core, stepped by the host at the grid, must track the deck over four edges: for each of OUT1, IN1- and IN1+ the
 * RMS of the difference under 1 % of that node's swing.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");
const reference = JSON.parse(fs.readFileSync(path.join(ROOT, "test/fixtures/ngspice/lm393-schmitt-tran.json"), "utf8")) as {
  t: number[];
  a: number[];
  o: number[];
  p: number[];
};

const part = (id: string, kind: string, pins: string[], params: Record<string, number> = {}) => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

function schmitt(): SimCircuit {
  return {
    components: [
      part("gnd", "ground", ["gnd"]),
      part("vs", "voltage_source", ["pos", "neg"], { voltage: 5 }),
      part("rpu", "resistor", ["a", "b"], { resistance: 1e4 }),
      part("r1", "resistor", ["a", "b"], { resistance: 1e4 }),
      part("r2", "resistor", ["a", "b"], { resistance: 1e4 }),
      part("r3", "resistor", ["a", "b"], { resistance: 1e5 }),
      part("rf", "resistor", ["a", "b"], { resistance: 1e5 }),
      part("cf", "capacitor", ["a", "b"], { capacitance: 1e-8 }),
      part("u1", "lm393", ["1", "2", "3", "4", "5", "6", "7", "8"]),
    ],
    wires: [
      wire("vs", "neg", "gnd", "gnd"),
      wire("vs", "pos", "u1", "8"),
      wire("u1", "4", "gnd", "gnd"),
      wire("u1", "5", "gnd", "gnd"),
      wire("u1", "6", "gnd", "gnd"),
      wire("vs", "pos", "rpu", "a"),
      wire("rpu", "b", "u1", "1"),
      wire("vs", "pos", "r1", "a"),
      wire("r1", "b", "u1", "3"),
      wire("r2", "a", "u1", "3"),
      wire("r2", "b", "gnd", "gnd"),
      wire("r3", "a", "u1", "1"),
      wire("r3", "b", "u1", "3"),
      wire("rf", "a", "u1", "1"),
      wire("rf", "b", "u1", "2"),
      wire("cf", "a", "u1", "2"),
      wire("cf", "b", "gnd", "gnd"),
    ],
  } as unknown as SimCircuit;
}

beforeAll(async () => {
  await initCore();
});

describe("lm393 on the core against an ngspice B-source deck of classic's law", () => {
  // The host at the 2 us grid, and at every 50th point (100 us host steps, the coarse cadence W3-C drifted at).
  for (const stride of [1, 50]) it(`tracks the Schmitt oscillator's .tran from ${2 * stride} us host steps: RMS under 1 % of the swing on OUT1, IN1- and IN1+`, () => {
    const runner = new HeadlessRunner({ engine: "core", coreSupportedKinds: new Set(["ground", "voltage_source", "resistor", "capacitor", "lm393"]) });
    runner.load(schmitt());
    expect(runner.activeEngine).toBe("core");
    const nodes = { o: ["u1", "1"], a: ["u1", "2"], p: ["u1", "3"] } as const;
    const got: Record<keyof typeof nodes, number[]> = { o: [], a: [], p: [] };
    let now = 0;
    for (const t of reference.t.filter((_, j) => j % stride === 0)) {
      runner.run({ durationS: t - now });
      now = t;
      const v = runner.readout.getNetV();
      for (const [k, [id, pin]] of Object.entries(nodes) as [keyof typeof nodes, readonly [string, string]][]) got[k].push(v[runner.netIdFor(id, pin)!]!);
    }
    for (const k of Object.keys(nodes) as (keyof typeof nodes)[]) {
      const want = reference[k].filter((_, j) => j % stride === 0);
      const swing = Math.max(...want) - Math.min(...want);
      const rms = Math.sqrt(want.reduce((s, w, j) => s + (got[k][j]! - w) ** 2, 0) / want.length);
      console.log(`lm393 schmitt vs ngspice, ${2 * stride} us: ${k} RMS ${rms.toExponential(3)} V, swing ${swing.toFixed(4)} V, ${((100 * rms) / swing).toFixed(4)} %`);
      expect(rms / swing, `${k}: RMS ${rms} V of a ${swing} V swing`).toBeLessThan(0.01);
    }
  });
});
