/**
 * Two reasons for a step to have no solution, in one step: transistors that
 * switch each other over (transistor-blinker.test.ts) in a circuit with a
 * supply that nothing joins to the first (floating-supply-return.test.ts).
 */
import { describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../../src/host/headless.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];

const part = (id: string, kind: string, pins: string, params: Record<string, number> = {}): Component =>
  ({ id, kind, pins: pins.split(" ").map((pinId) => ({ id: pinId })), params });
const battery = (id: string): Component =>
  part(id, "battery_pack", "pos neg", { voltage: 5, rInternal: 0.5, capacityAh: 2, charge: 1 });
const npn = (id: string): Component =>
  part(id, "bjt_npn", "c b e", { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 });
const resistor = (id: string, resistance: number): Component => part(id, "resistor", "a b", { resistance });
const capacitor = (id: string): Component => part(id, "capacitor", "a b", { capacitance: 1e-7 });

/**
 * A transistor pair on `supply`, and an inverter chain on bat2 whose input is
 * bat1 through an open button. `grounds` ohms join the two, if given.
 */
function boards(pair: "blinker" | "latch", supply: "bat1" | "bat2", grounds?: number, rc: [number, number] = [1e3, 1e3]): SimCircuit {
  const components = [
    battery("bat1"), battery("bat2"), part("button", "push_button", "a b", { closed: 0 }),
    part("ic", "74ls04", "1a 1y 2a 2y 3a 3y gnd 4y 4a 5y 5a 6y 6a vcc"),
    npn("q1"), npn("q2"), resistor("rc1", rc[0]), resistor("rc2", rc[1]), resistor("rb1", 47e3), resistor("rb2", 47e3),
  ];
  const wires = [
    "bat2.pos ic.vcc", "bat2.neg ic.gnd", "bat1.pos button.a", "button.b ic.1a",
    "ic.1y ic.2a", "ic.2y ic.3a", "ic.3y ic.4a", "ic.4y ic.5a", "ic.5y ic.6a",
    `${supply}.pos rc1.a`, "rc1.b q1.c", `${supply}.pos rc2.a`, "rc2.b q2.c", `${supply}.neg q1.e`, `${supply}.neg q2.e`,
  ];
  if (pair === "latch") wires.push("q1.c rb2.a", "rb2.b q2.b", "q2.c rb1.a", "rb1.b q1.b");
  else {
    components.push(capacitor("c1"), capacitor("c2"));
    wires.push(`${supply}.pos rb1.a`, "rb1.b q1.b", `${supply}.pos rb2.a`, "rb2.b q2.b", "q1.c c1.a", "c1.b q2.b", "q2.c c2.a", "c2.b q1.b");
  }
  if (grounds !== undefined) {
    components.push(resistor("grounds", grounds));
    wires.push("grounds.a bat1.neg", "grounds.b bat2.neg");
  }
  return {
    components,
    wires: wires.map((wire) => {
      const [[fromComponent, fromPin], [toComponent, toPin]] = wire.split(" ").map((end) => end.split("."));
      return { from_component: fromComponent!, from_pin: fromPin!, to_component: toComponent!, to_pin: toPin! };
    }),
  };
}

/** Collector voltages above the pair's own ground, q1's turn-off times, and the largest move of bat2's ground. */
function run(circuit: SimCircuit, supply: "bat1" | "bat2", durationS: number) {
  const runner = new HeadlessRunner();
  runner.load(circuit);
  const { engine } = runner;
  const volts = (id: string, pin: string): number => engine.getNetV()[engine.getNetIdForPin(id, pin)!]!;
  const collector = (id: string): number => volts(id, "c") - volts(supply, "neg");
  const rises: number[] = [];
  let high = true;
  let groundMoved = 0;
  const result = runner.run({
    durationS,
    onSample: ({ simTime }) => {
      const now = collector("q1") > 1.75;
      if (now && !high) rises.push(simTime);
      high = now;
      groundMoved = Math.max(groundMoved, Math.abs(volts("bat2", "neg")));
    },
  });
  return {
    simulatedS: result.simulatedS,
    collectors: [collector("q1"), collector("q2")],
    period: (rises.at(-1)! - rises[1]!) / (rises.length - 2),
    groundMoved,
    chain: volts("ic", "6y") - volts("bat2", "neg"),
  };
}

describe("a transistor pair in a circuit with a floating supply", () => {
  it.each(["bat1", "bat2"] as const)("blinks on %s as with the grounds joined", (supply) => {
    const floating = run(boards("blinker", supply), supply, 0.03);
    const joined = run(boards("blinker", supply, 1e6), supply, 0.03);
    expect(floating.simulatedS).toBeCloseTo(0.03, 9);
    expect(Math.abs(floating.period / joined.period - 1)).toBeLessThan(0.002);
    // A pair on the floating supply itself can still take it along.
    if (supply === "bat2") return;
    expect(floating.groundMoved).toBeLessThan(1e-3);
    expect(floating.chain).toBeCloseTo(joined.chain, 3);
  });

  it.each([
    ["bat1", [1e3, 1e3]], ["bat2", [1e3, 1e3]], ["bat2", [470, 1012]], ["bat2", [1012, 470]],
  ] as const)("falls to the same side as with the grounds joined, on %s with collector resistors %j", (supply, rc) => {
    const floating = run(boards("latch", supply, undefined, [...rc]), supply, 1e-3);
    const joined = run(boards("latch", supply, 1e6, [...rc]), supply, 1e-3);
    expect(floating.simulatedS).toBeCloseTo(1e-3, 9);
    floating.collectors.forEach((volts, k) => expect(volts).toBeCloseTo(joined.collectors[k]!, 3));
    expect(floating.groundMoved).toBeLessThan(1e-3);
  });
});
