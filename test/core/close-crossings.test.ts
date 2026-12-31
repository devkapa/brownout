import { beforeAll, describe, expect, it } from "vitest";
import type { Circuit } from "../../src/circuit/types.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";

// Two parts whose thresholds on one node stand a few nV apart are crossed
// within 1e-15 s of each other by a fast enough edge. The second crossing used
// to be dropped there, and a part waiting for it waited for ever.

beforeAll(async () => {
  await initCore();
});

type Part = { id: string; kind: string; pins: { id: string }[]; params: Record<string, unknown> };
const P = (id: string, kind: string, pins: string[], params: Record<string, unknown> = {}): Part => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const W = (...n: string[]) =>
  n.slice(1).map((x) => {
    const [a, b] = [n[0]!.split("."), x.split(".")];
    return { from_component: a[0]!, from_pin: a[1]!, to_component: b[0]!, to_pin: b[1]! };
  });
const chip = (id: string) => P(id, "ne555", ["1", "2", "3", "4", "5", "6", "7", "8"]);

/** The last change of chip `t`'s flip-flop, and how many it made by `tEnd`. */
function run(c: Circuit, tEnd: number, frames: number) {
  const e = new CoreEngine();
  e.load(c);
  e.enableTrace(true);
  for (let k = 1; k <= frames; k++) e.advance((k * tEnd) / frames);
  expect(e.lastAdvanceFailure ?? null).toBeNull();
  const t = e.readTrace().filter((x) => x.key === "t").map((x) => x.t);
  e.dispose();
  return { n: t.length, last: t.at(-1)! };
}

describe("two 555s on one fast timing capacitor, a bypass capacitor on one's CTL", () => {
  it.each([
    [5, 1000, 220, 1e-9],
    [12, 1000, 220, 1e-9],
    [5, 1000, 330, 1e-9],
    [5, 1000, 1000, 1e-10],
    [5, 1000, 1000, 2.2e-10],
    [5, 4700, 220, 1e-9],
    [12, 1500, 330, 6.8e-10],
  ])("%d V, %d and %d ohm, %d F: keeps running once CTL has settled", (vs, ra, rb, ct) => {
    const board = {
      components: [
        P("v", "voltage_source", ["pos", "neg"], { voltage: vs }), chip("t"), chip("x"),
        P("ra", "resistor", ["a", "b"], { resistance: ra }), P("rb", "resistor", ["a", "b"], { resistance: rb }),
        P("ct", "capacitor", ["a", "b"], { capacitance: ct }), P("cc", "capacitor", ["a", "b"], { capacitance: 1e-8 }),
      ],
      wires: [...W("v.pos", "t.8", "t.4", "x.8", "x.4", "ra.a"), ...W("v.neg", "t.1", "x.1", "ct.b", "cc.b"), ...W("t.7", "ra.b", "rb.a"), ...W("rb.b", "t.2", "t.6", "x.2", "x.6", "ct.a"), ...W("t.5", "cc.a")],
    } as unknown as Circuit;
    // CTL is within a few nV of the other chip's reference after some 0.7 ms.
    const [one, many] = [run(board, 2e-3, 1), run(board, 2e-3, 7)];
    expect(2e-3 - one.last).toBeLessThan(2 * (ra + 2 * rb) * ct + 5e-6);
    expect(many).toEqual(one);
  });
});

describe("Schmitt gates on supplies a few nV apart, one fast edge on their inputs", () => {
  it.each([0, 2e-9, 1e-8, 1e-7, 1e-6])("%d V apart: every gate follows every edge", (apart) => {
    const pins = ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"];
    const [r, c, per] = [1e3, 1e-11, 4.4e-6];
    const gates = [0, 1, 2];
    const board = {
      components: [
        P("g", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 5, td: per / 4, tr: 1e-9, tf: 1e-9, pw: per / 2, per }),
        P("r", "resistor", ["a", "b"], { resistance: r }), P("c", "capacitor", ["a", "b"], { capacitance: c }),
        ...gates.flatMap((i) => [P(`v${i}`, "voltage_source", ["pos", "neg"], { voltage: 5 + i * apart }), P(`u${i}`, "74hc14", pins)]),
      ],
      wires: [...W("g.pos", "r.a"), ...W("r.b", "c.a", ...gates.map((i) => `u${i}.1a`)), ...W("g.neg", "c.b", ...gates.flatMap((i) => [`v${i}.neg`, `u${i}.gnd`])), ...gates.flatMap((i) => W(`v${i}.pos`, `u${i}.vcc`))],
    } as unknown as Circuit;
    const e = new CoreEngine();
    e.load(board);
    for (let half = 1; half <= 12; half++) {
      e.advance(per * (half / 2 + 0.2));
      const v = e.getNetV();
      const high = gates.map((i) => v[e.getNetIdForPin(`u${i}`, "1y")!]! > 2.5);
      // The input is HIGH over the odd halves' ends, and a gate inverts it.
      expect(high, `half ${half}`).toEqual(gates.map(() => half % 2 === 0));
    }
    e.dispose();
  });
});
