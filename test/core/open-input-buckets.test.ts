/**
 * An open IC input on the core follows classic's 10 ms floating buckets (classic's `_floatingLogicHigh`: bucket
 * `floor((t + 1e-12) / 0.01)`, one seed per pin per bucket), one family at a time: 74HC (a combinational 74hc138 and
 * a sequential 74hc74), 74LS (a 74ls00, whose open input reads HIGH in every bucket) and CD4000 (a cd4017 counting
 * its own floating clock). The cd4511's open controls and data pins are in decoder-engine.test.ts.
 *
 * Both engines are sampled at the middle of 100 consecutive buckets. Classic reads a floating pin at the START of
 * the step it is solving (`simTime` moves on only after the solve), so it is stepped in 1 ms steps here: every
 * sample's last classic step then starts inside the sample's own bucket, as the core's read at the sample does.
 */

import { afterAll, beforeAll, describe, expect, it } from "vitest";
import { SimEngine } from "../../src/sim/engine/sim-engine.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { BUNDLED_DEFAULT_PARTS, resetPartLibrary } from "../../src/parts/part-library.js";

type SimComponent = SimCircuit["components"][number];
const wire = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

/** `kind` on a 5 V supply: `tied` pins to a rail, every pin in `outputs` loaded by 100k to ground, the rest open. */
function build(kind: string, tied: Record<string, boolean>, outputs: string[]): SimCircuit {
  const cat = BUNDLED_DEFAULT_PARTS.find((p) => p.kind === kind)!;
  const components: SimComponent[] = [
    { id: "vsrc", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } },
    { id: "u1", kind, catalogUid: cat.uid, pins: cat.pin_layout.map((p) => ({ id: p.id })), params: {} },
  ];
  const wires: SimCircuit["wires"] = [wire("vsrc", "pos", "u1", "vcc"), wire("vsrc", "neg", "u1", "gnd")];
  for (const [pin, high] of Object.entries(tied)) wires.push(wire("vsrc", high ? "pos" : "neg", "u1", pin));
  for (const pin of outputs) {
    components.push({ id: `r_${pin}`, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 100000 } });
    wires.push(wire("u1", pin, `r_${pin}`, "a"), wire(`r_${pin}`, "b", "vsrc", "neg"));
  }
  return { components, wires };
}

/** Mid-bucket samples over one second: each output slot that disagrees, as `t pin core/classic`, and how many
 * output patterns the core showed. */
function followBuckets(kind: string, tied: Record<string, boolean>, outputs: string[]): { diffs: string[]; patterns: number } {
  const circuit = build(kind, tied, outputs);
  const core = new CoreEngine();
  core.load(circuit, new Set([...CORE_IMPLEMENTED_KINDS, kind]));
  const classic = new SimEngine();
  classic.load(build(kind, tied, outputs));
  const diffs: string[] = [];
  const seen = new Set<string>();
  for (let k = 0; k < 100; k++) {
    const at = 5e-3 + k * 10e-3;
    core.advance(at);
    for (let i = 0; i < 10; i++) classic.step(1e-3);
    seen.add(outputs.map((pin) => core.digitalState[`u1/${pin}`]).join(""));
    for (const pin of outputs) {
      const c = core.digitalState[`u1/${pin}`], k2 = classic.digitalState[`u1/${pin}`];
      if (c !== k2) diffs.push(`${at.toFixed(3)} ${pin} ${c}/${k2}`);
    }
  }
  return { diffs, patterns: seen.size };
}

beforeAll(async () => {
  await initCore();
});
afterAll(() => resetPartLibrary());

describe("an open IC input follows classic's 10 ms floating buckets on the core", () => {
  it("74HC: a 74hc138 with a0 open selects y0 or y1 bucket by bucket", () => {
    const { diffs, patterns } = followBuckets("74hc138", { a1: false, a2: false, e1n: false, e2n: false, e3: true }, ["y0n", "y1n"]);
    expect(diffs).toEqual([]);
    expect(patterns).toBe(2);
  });

  it("74HC: a 74hc74 with /PRE open is set by the first bucket that reads it LOW and holds q HIGH after", () => {
    const { diffs, patterns } = followBuckets(
      "74hc74",
      { clr1_n: true, d1: false, clk1: false, clr2_n: true, pre2_n: true, d2: false, clk2: false },
      ["q1", "q1_n"],
    );
    expect(diffs).toEqual([]);
    expect(patterns).toBe(2);
  });

  it("74LS: a 74ls00 with 1b open reads it HIGH in every bucket, so 1y = NAND(1, 1) stays LOW", () => {
    const { diffs, patterns } = followBuckets("74ls00", { "1a": true, "2a": false, "2b": false, "3a": false, "3b": false, "4a": false, "4b": false }, ["1y"]);
    expect(diffs).toEqual([]);
    expect(patterns).toBe(1);
  });

  it("CD4000: a cd4017 with clk open counts each floating rising edge, bucket by bucket", () => {
    const outs = ["q0", "q1", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "co"];
    const { diffs, patterns } = followBuckets("cd4017", { clkinh: false, reset: false }, outs);
    expect(diffs).toEqual([]);
    expect(patterns).toBeGreaterThan(3);
  });
});
