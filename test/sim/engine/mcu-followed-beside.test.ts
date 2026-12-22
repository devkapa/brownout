/**
 * A board whose interval is taken back for one of its wires keeps what its other wires, and the rest of the circuit,
 * did in that interval.
 *
 * The solver places a drive in the interval where a chip or the program needs it (pin-sync.ts). That solves the whole
 * circuit again, so a pulse the first solve had shown a chip behind a gate must be shown to it again, and a pair of
 * transistors that switched over must get through that instant a second time.
 */
import { describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../../src/host/headless.js";
import { advanceFixedStep } from "../../../src/sim/fixed-step.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { ScriptedMcu, type Op } from "./pin-read-programs.js";
import { counter, duration, edge, held, onAdaptiveSteps, onUno, unoCircuit, wire, type Chip, type Edge } from "./uno-chips.js";

const capacitor = (id: string, on: string, capacitance: number, to = "0"): Chip =>
  ({ id, kind: "capacitor", in: { a: on, b: to }, params: { capacitance } });
const resistor = (id: string, a: string, b: string, resistance: number): Chip => ({ id, kind: "resistor", in: { a, b }, params: { resistance } });

const TRANSISTOR = { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1 };
/** Two transistors that switch each other over about every millisecond, on the board's own 5 V. */
const BLINKER: Chip[] = [
  { id: "q1", kind: "bjt_npn", in: { c: "q1.c", b: "q1.b" }, params: TRANSISTOR },
  { id: "q2", kind: "bjt_npn", in: { c: "q2.c", b: "q2.b" }, params: TRANSISTOR },
  resistor("rc1", "1", "q1.c", 1e3), resistor("rc2", "1", "q2.c", 1e3),
  resistor("rb1", "1", "q1.b", 47e3), resistor("rb2", "1", "q2.b", 47e3),
  capacitor("k1", "q1.c", 22e-9, "q2.b"), capacitor("k2", "q2.c", 24e-9, "q1.b"),
];

/** The chips' circuit with a board that makes `ops`, which are in order of time. */
function scripted(circuit: SimCircuit, engine: { state: { arduinos: Map<string, ScriptedMcu> } }, load: (circuit: SimCircuit) => void, ops: readonly Op[]): ScriptedMcu {
  load(circuit);
  const board = new ScriptedMcu(ops, true);
  engine.state.arduinos.set("uno", board);
  return board;
}
const insideOf = (engine: SimEngine) => engine as unknown as { state: { arduinos: Map<string, ScriptedMcu> } };
const drive = (t: number, pin: string, high: boolean): Op => ({ t, do: "drive", pin, state: high ? "out-high" : "out-low" });

describe("a chip clocked through a gate", () => {
  const INVERTER: Chip = { id: "g", kind: "74ls04", in: { "1a": "p0" } };
  const gated = counter("u", { clk: "g.1y", "/load": "1" });

  it("counts each pulse longer than a step beside a counter with a capacitor on its clock", () => {
    const chips = [INVERTER, gated, counter("v", { clk: "p2", "/load": "1" }), capacitor("c", "p2", 100e-12)];
    for (let phase = 0; phase < 100; phase += 10) {
      // D8 is high for 250 us and low for 150 us, and D10 makes a pulse of 45 us while D8 is high.
      const edges: Edge[] = [
        edge(1, 1, 500 + phase),
        ...Array.from({ length: 13 }, () => [edge(0, 1, 160), edge(2, 1, 45), edge(2, 0, 45), edge(0, 0, 150)]).flat(),
        edge(3, 1, 500),
      ];
      // The inverter's output rises once more as the board starts.
      const want = { u: { count: 14 }, v: { count: 13 } };
      expect.soft(held(onUno(chips, edges, 100e-6), chips), `begun ${phase} us later`).toMatchObject(want);
      if (phase === 0) {
        expect.soft(held(onAdaptiveSteps(unoCircuit(chips, edges), duration(edges) + 1e-3), chips), "adaptive steps").toMatchObject(want);
      }
    }
  });

  it("counts each pulse longer than a step while the program reads a slow line", () => {
    const h = 100e-6;
    const chips = [INVERTER, gated, resistor("r", "p2", "r.b", 10e3), capacitor("c", "r.b", 100e-12)];
    const { components, wires } = unoCircuit(chips, []);
    const circuit = { components, wires: [...wires, wire("uno", "d3", "r", "b")] };
    // In the first two D8 falls just as the step of the read begins, which leaves a gate less than its delay to answer in.
    for (const phaseS of [-h / 2 + 5e-9, -h / 2 + 50e-9, ...Array.from({ length: 10 }, (_, i) => (i * h) / 10)]) {
      const from = 1e-3 + phaseS;
      const ops: Op[] = Array.from({ length: 12 }, (_, i) => [
        drive(from + i * 4 * h, "d8", true),
        drive(from + (i * 4 + 1.5) * h, "d8", false),
        drive(1e-3 + (i * 4 + 1.92) * h, "d10", i % 2 === 0),
        { t: 1e-3 + (i * 4 + 1.97) * h, do: "read", pin: "d3", kind: "rc" } as const,
      ]).flat();
      ops.push(drive(1e-7, "d8", false), drive(1e-7, "d10", false));
      ops.sort((a, b) => a.t - b.t);
      const engine = new SimEngine();
      scripted(circuit, insideOf(engine), (c) => engine.load(c), ops);
      while (engine.simTime < 0.9e-3) engine.step(h);
      const before = engine.getIcState("u")!.count!;
      while (engine.simTime < ops.at(-1)!.t + 5 * h) engine.step(h);
      expect.soft((engine.getIcState("u")!.count! - before + 16) % 16, `begun ${phaseS * 1e6} us later`).toBe(12);
    }
  });

  it("counts a pulse of two instructions made just after a step begins and a wire nothing reads moves", () => {
    const [h, cycle] = [20e-6, 62.5e-9];
    const chips = [INVERTER, gated, { ...INVERTER, id: "g2", in: { "1a": "p2" } }, counter("v", { clk: "g2.1y", "/load": "1" })];
    const { components, wires } = unoCircuit(chips, []);
    for (const intoStep of [5e-9, 40e-9, 100e-9, 180e-9, 300e-9]) {
      // D8 clocks the counter nothing reads, and D10 the one the program reads back.
      const ops: Op[] = [drive(1e-7, "d8", false), drive(1e-7, "d10", false), ...Array.from({ length: 13 }, (_, i) => {
        const at = 2e-3 + i * 3 * h + intoStep;
        return [
          drive(at, "d8", i % 2 === 0), drive(at + cycle, "d10", true), drive(at + 3 * cycle, "d10", false),
          { t: at + 0.4 * h, do: "read", pin: "a5", kind: "counter" } as const,
        ];
      }).flat()];
      const engine = new SimEngine();
      scripted({ components, wires: [...wires, wire("v", "qa", "uno", "a5")] }, insideOf(engine), (c) => engine.load(c), ops);
      while (engine.simTime < 1.9e-3) engine.step(h);
      const before = engine.getIcState("v")!.count!;
      while (engine.simTime < 2e-3 + 45 * h) engine.step(h);
      expect.soft((engine.getIcState("v")!.count! - before + 16) % 16, `${intoStep * 1e9} ns into the step`).toBe(13);
    }
  });

  it("takes no solves from a clock the program reads back, however fast it is", () => {
    const chips = [INVERTER, gated, { ...INVERTER, id: "g2", in: { "1a": "p2" } }, counter("v", { clk: "g2.1y", "/load": "1" })];
    const { components, wires } = unoCircuit(chips, []);
    const run = (fastHz: number) => {
      const from = 2.013e-3;
      const slow: Op[] = Array.from({ length: 203 }, (_, i) => {
        const at = from + i * 20e-6;
        return [drive(at, "d8", true), drive(at + 10e-6, "d8", false), { t: at + 16e-6, do: "read", pin: "a5", kind: "counter" } as const];
      }).flat();
      const fast = Array.from({ length: Math.round(203 * 20e-6 * fastHz) }, (_, i) => {
        const at = from + 0.1e-6 + i / fastHz;
        return [drive(at, "d10", true), drive(at + 0.5 / fastHz, "d10", false)];
      }).flat();
      const ops = [drive(1e-7, "d8", false), drive(1e-7, "d10", false), ...slow, ...fast].sort((a, b) => a.t - b.t);
      const engine = new SimEngine();
      const board = scripted({ components, wires: [...wires, wire("u", "qa", "uno", "a5")] }, insideOf(engine), (c) => engine.load(c), ops);
      while (engine.simTime < 7e-3) engine.step(100e-6);
      return { count: engine.getIcState("u")!.count, reads: board.reads.map(({ value }) => value), solves: engine.electricalSolveCount };
    };
    const alone = run(0);
    expect(alone.reads.every((value, i) => i === 0 || value !== alone.reads[i - 1])).toBe(true);
    for (const fastHz of [100e3, 500e3, 1e6]) {
      const beside = run(fastHz);
      expect.soft({ count: beside.count, reads: beside.reads }, `${fastHz / 1e3} kHz`).toEqual({ count: alone.count, reads: alone.reads });
      expect.soft(beside.solves, `${fastHz / 1e3} kHz`).toBeLessThan(alone.solves * 1.2);
    }
  });
});

describe("a board beside two transistors that switch each other over", () => {
  it("clocks a counter through a wire with a capacitor once for each pulse", () => {
    const chips = [counter("u", { "/load": "1" }), capacitor("c", "p0", 1e-9), ...BLINKER];
    for (const [first, high, low] of [[900, 5, 20], [931, 8, 33], [1024, 17, 32], [1086, 23, 58]] as const) {
      const edges = [edge(1, 1, first), ...Array.from({ length: 111 }, () => [edge(0, 1, high), edge(0, 0, low)]).flat()];
      const runner = new HeadlessRunner();
      runner.load(unoCircuit(chips, edges));
      expect(runner.run({ durationS: duration(edges) + 1e-3 }).hitMinStep).toBe(false);
      expect.soft(held(runner.engine, chips), `${high} us high, ${low} us low`).toMatchObject({ u: { count: 111 % 16 } });
    }
  });

  it("reads what it has just driven, through a resistor and through a slow line", () => {
    for (const [name, ohms, line] of [["resistor", 220, []], ["slow line", 10e3, [capacitor("c", "r.b", 100e-12)]]] as const) {
      const { components, wires } = unoCircuit([resistor("r", "p2", "r.b", ohms), ...line, ...BLINKER], []);
      const ops: Op[] = [drive(1e-7, "d10", false), ...Array.from({ length: 800 }, (_, i) => {
        const at = 1e-3 + i * 23e-6;
        return [drive(at, "d10", i % 2 === 0), { t: at + 8e-6, do: "read", pin: "d3", kind: "rc" } as const];
      }).flat()];
      const runner = new HeadlessRunner();
      const board = scripted({ components, wires: [...wires, wire("uno", "d3", "r", "b")] }, insideOf(runner.engine), (c) => runner.load(c), ops);
      expect(runner.run({ durationS: 0.021 }).hitMinStep).toBe(false);
      expect(board.reads).toHaveLength(800);
      expect.soft(board.reads.filter(({ value }, i) => value !== (i % 2 === 0 ? 1 : 0)), name).toEqual([]);
    }
  });

  it("does both at once in fixed steps, whose parts do not add up to the step exactly", () => {
    const chips = [
      counter("u", { "/load": "1" }), capacitor("c", "p0", 1e-9), resistor("r", "p2", "r.b", 10e3), capacitor("cr", "r.b", 100e-12), ...BLINKER,
    ];
    const { components, wires } = unoCircuit(chips, []);
    for (const [h, periodS] of [[1e-3, 31e-6], [100e-6, 38e-6], [100e-6, 31e-6]] as const) {
      const pulseCount = Math.round(8e-3 / periodS);
      const ops: Op[] = [drive(1e-7, "d8", false), drive(1e-7, "d10", false), ...Array.from({ length: pulseCount }, (_, i) => {
        const at = 1.5e-3 + i * periodS;
        return [
          drive(at, "d8", true), drive(at + 1e-6, "d10", i % 2 === 0), drive(at + 8e-6, "d8", false),
          { t: at + 0.6 * periodS, do: "read", pin: "d3", kind: "rc" } as const,
        ];
      }).flat()];
      const engine = new SimEngine();
      const board = scripted({ components, wires: [...wires, wire("uno", "d3", "r", "b")] }, insideOf(engine), (c) => engine.load(c), ops);
      while (engine.simTime < 12e-3) expect(advanceFixedStep(engine, h).converged).toBe(true);
      const label = `stepping ${h * 1e6} us, a pulse every ${periodS * 1e6} us`;
      expect.soft(engine.getIcState("u"), label).toMatchObject({ count: pulseCount % 16 });
      expect.soft(board.reads.filter(({ value }, i) => value !== (i % 2 === 0 ? 1 : 0)), label).toEqual([]);
    }
  });
});
