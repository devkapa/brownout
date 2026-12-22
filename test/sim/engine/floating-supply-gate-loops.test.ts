/**
 * Two reasons for a circuit never to start, in one circuit: a latch, whose
 * gates start with no level to hold (gate-loops.test.ts), on a supply whose
 * only link to the first is an open button (floating-supply-return.test.ts).
 */
import { describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];

const part = (id: string, kind: string, pins: string, params: Record<string, number> = {}): Component =>
  ({ id, kind, pins: pins.split(" ").map((pinId) => ({ id: pinId })), params });
const battery = (id: string): Component =>
  part(id, "battery_pack", "pos neg", { voltage: 5, rInternal: 0.5, capacityAh: 2, charge: 1 });
const button = (id: string, closed: 0 | 1): Component => part(id, "push_button", "a b", { closed });
const resistor = (id: string, resistance: number): Component => part(id, "resistor", "a b", { resistance });

/** A NAND latch with set and reset buttons on bat2; "link" joins the two grounds. */
const latch = (closed: Record<"link" | "set" | "reset", 0 | 1>): SimCircuit => ({
  components: [
    battery("bat1"), battery("bat2"), resistor("load", 1e3), button("link", closed.link),
    part("u", "74ls00", "1a 1b 1y 2a 2b 2y gnd 3y 3a 3b 4y 4a 4b vcc"),
    resistor("rs", 10e3), resistor("rr", 10e3), button("set", closed.set), button("reset", closed.reset),
  ],
  wires: [
    "bat1.pos load.a", "load.b bat1.neg", "bat1.neg link.a", "link.b bat2.neg",
    "bat2.pos u.vcc", "bat2.neg u.gnd", "u.1y u.2b", "u.2y u.1b",
    "bat2.pos rs.a", "rs.b u.1a", "u.1a set.a", "set.b bat2.neg",
    "bat2.pos rr.a", "rr.b u.2a", "u.2a reset.a", "reset.b bat2.neg",
  ].map((wire) => {
    const [[fromComponent, fromPin], [toComponent, toPin]] = wire.split(" ").map((end) => end.split("."));
    return { from_component: fromComponent!, from_pin: fromPin!, to_component: toComponent!, to_pin: toPin! };
  }),
});

const run = (engine: SimEngine, h: number): void => {
  for (let step = 0; step < 20; step++) {
    engine.step(h);
    expect(engine.lastConverged, `step ${step}`).toBe(true);
  }
};
/** Q and /Q against the latch's own ground. */
const outputs = (engine: SimEngine): number[] => {
  const volts = (pin: string): number => engine.getNetV()[engine.getNetIdForPin("u", pin)!]!;
  return [volts("1y") - volts("gnd"), volts("2y") - volts("gnd")];
};

describe("a latch on a second supply behind an open button", () => {
  it.each([1e-3, 1e-5, 1e-8])("starts, sets, resets and holds as with the grounds joined, at %s s steps", (h) => {
    const sides = [0, 1].map((link) => ({ engine: new SimEngine(), closed: { link: link as 0 | 1, set: 0 as 0 | 1, reset: 0 as 0 | 1 } }));
    const [floating] = sides;
    /** The latch's outputs, the same on both sides. */
    const compare = (): number[] => {
      const [actual, expected] = sides.map(({ engine, closed }) => {
        engine.load(latch(closed));
        run(engine, h);
        return outputs(engine);
      });
      actual!.forEach((volts, k) => expect(volts).toBeCloseTo(expected![k]!, 6));
      return expected!;
    };

    compare();
    for (const [id, level] of [["set", 5], ["reset", 0], ["set", 5]] as const) {
      for (const pressed of [1, 0] as const) {
        for (const side of sides) side.closed[id] = pressed;
        expect(compare()[0]).toBeCloseTo(level, 1);
      }
    }
    // Joining the grounds afterwards disturbs neither the latch nor the step.
    floating!.closed.link = 1;
    expect(compare()[0]).toBeCloseTo(5, 1);
    const { engine } = floating!;
    expect(engine.getNetV()[engine.getNetIdForPin("u", "gnd")!]).toBeCloseTo(0, 6);
  });
});
