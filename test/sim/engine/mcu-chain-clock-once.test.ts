/**
 * A clocked chip fed by another clocked chip counts each edge once.
 *
 * Chips an MCU clocks replay its edges after each MCU step, and a chip fed by
 * one of them replays the levels that chip moved to (EDGEIC,
 * mcu-edge-ordered-ics). The solve that pass reads still shows the feeding
 * chip's outputs from before its replay. A 74HC74 clocked by a 74LS161's QA
 * replayed QA's rise, then read QA low in that solve and high in the next,
 * and toggled twice: on a parallel load, on a plain count, and on a fall.
 *
 * Every circuit here is held to the same wiring driven by voltage sources
 * instead of an Uno, one edge at a time with several solves after each, so
 * nothing in it is replayed.
 */
import { describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { EEPROM_POWER_ON_DELAY_S } from "../../../src/sim/engine/devices/digital-ics.js";
import {
  chipParts, counter, duration, edge, held, onAdaptiveSteps, onUno, OUTPUTS, PIN_COUNT, pulses, toggle, unoCircuit, wire,
  type Chip, type Edge,
} from "./uno-chips.js";

/**
 * The same chips with a voltage source for each board pin, moved one edge at a time, after `leadInS` of the
 * first circuit (an EEPROM ignores writes for its 5 ms power-on delay, EDGEIC5).
 */
function onSources(chips: Chip[], edges: Edge[], leadInS = 0): SimEngine {
  const levels: number[] = Array.from({ length: PIN_COUNT }, () => 0);
  const circuit = (): SimCircuit => {
    const { components, wires } = chipParts(chips, (name) => name === "0" ? ["rail", "n"] : name === "1" ? ["rail", "p"] : [name, "p"]);
    const supply = (id: string, voltage: number): void => {
      components.push({ id, kind: "voltage_source", pins: [{ id: "p" }, { id: "n" }], params: { voltage } });
      if (id !== "rail") wires.push(wire(id, "n", "rail", "n"));
    };
    supply("rail", 5);
    levels.forEach((level, pin) => supply(`p${pin}`, level * 5));
    components.push({ id: "ground", kind: "ground", pins: [{ id: "gnd" }], params: {} });
    wires.push(wire("rail", "n", "ground", "gnd"));
    return { components, wires };
  };
  const engine = new SimEngine();
  engine.load(circuit());
  const settle = (): void => { for (let i = 0; i < 8; i++) engine.step(1e-6); };
  settle();
  for (let i = 0; i < Math.ceil(leadInS / 1e-4); i++) engine.step(1e-4);
  for (const { pin, level } of edges) {
    levels[pin] = level;
    engine.load(circuit());
    settle();
  }
  return engine;
}

const cases: Array<{ name: string; chips: Chip[]; edges: Edge[]; want: Record<string, Record<string, unknown>> }> = [
  {
    name: "a 74LS161 parallel load that raises QA toggles a 74HC74 once",
    chips: [counter("u", { a: "1" }), toggle("f", "u.qa")],
    edges: pulses(0, 1),
    want: { u: { count: 1 }, f: { q1: 1, q1n: 0 } },
  },
  {
    name: "a 74LS161 parallel load that drops QA does not toggle a 74HC74",
    chips: [counter("u", { a: "p2" }), toggle("f", "u.qa")],
    edges: [edge(2, 1), ...pulses(0, 1, 500), edge(2, 0), ...pulses(0, 1, 500)],
    want: { u: { count: 0 }, f: { q1: 1 } },
  },
  {
    name: "a counting 74LS161 toggles a 74HC74 once for each rise of QA",
    chips: [counter("u"), toggle("f", "u.qa")],
    edges: [edge(1, 1), ...pulses(0, 3)],
    want: { u: { count: 3 }, f: { q1: 0 } },
  },
  {
    name: "a 74LS161's ripple carry clocks a 74HC74 once",
    chips: [counter("u", { a: "p2", b: "1", c: "1", d: "1" }), toggle("f", "u.rco")],
    edges: [...pulses(0, 1), edge(1, 1), ...pulses(0, 1, 300), ...pulses(0, 1, 300)],
    want: { u: { count: 0 }, f: { q1: 1 } },
  },
  {
    name: "a ripple of three 74LS161s counts each stage once",
    chips: [counter("a"), counter("b", { clk: "a.qa", "/load": "1" }), counter("c", { clk: "b.qa", "/load": "1" })],
    edges: [edge(1, 1), ...pulses(0, 5, 130)],
    want: { a: { count: 5 }, b: { count: 3 }, c: { count: 2 } },
  },
  {
    name: "a CD4017's carry clocks the next CD4017 once",
    chips: [{ id: "a", kind: "cd4017", in: { clk: "p0", reset: "p1" } }, { id: "b", kind: "cd4017", in: { clk: "a.co", reset: "p1" } }],
    edges: [...pulses(1, 1), ...pulses(0, 10, 40)],
    want: { a: { count: 0 }, b: { count: 1 } },
  },
  {
    name: "a 74LS173 loading a clock level clocks a 74LS161 once",
    chips: [{ id: "r", kind: "74ls173", in: { clk: "p0", d1: "1" } }, counter("u", { clk: "r.q1", "/load": "1" })],
    edges: pulses(0, 1),
    want: { r: { q1: 1 }, u: { count: 1 } },
  },
  {
    name: "a 74HC165's parallel load clocks a 74HC74 once",
    chips: [{ id: "s", kind: "74hc165", in: { "/pl": "p0", d7: "1" } }, toggle("f", "s.q7")],
    edges: [edge(0, 1)],
    want: { s: { shift: 0x80 }, f: { q1: 1 } },
  },
  {
    name: "a 74HC595 output clocks a 74HC595 once",
    chips: [
      { id: "s", kind: "74hc595", in: { srclk: "p0", rclk: "p1", ser: "1", "/srclr": "1" } },
      { id: "t", kind: "74hc595", in: { srclk: "s.qa", rclk: "0", ser: "1", "/srclr": "1" } },
    ],
    edges: [...pulses(0, 1), ...pulses(1, 1)],
    want: { s: { shift: 1, latch: 1 }, t: { shift: 1 } },
  },
  {
    name: "a 74LS161 counts the clocks that follow the release of its /CLR by a 74HC74",
    chips: [{ ...toggle("f", "p1"), in: { ...toggle("f", "p1").in, d1: "1" } }, counter("u", { "/clr": "f.q1", "/load": "1" })],
    edges: [edge(1, 1), ...pulses(0, 3)],
    want: { f: { q1: 1 }, u: { count: 3 } },
  },
  {
    name: "a CD4017 counts the clocks that follow the release of its RESET by a 74HC74",
    chips: [{ ...toggle("f", "p1"), in: { ...toggle("f", "p1").in, d1: "1" } }, { id: "c", kind: "cd4017", in: { clk: "p0", reset: "f.q1_n" } }],
    edges: [edge(1, 1), ...pulses(0, 3)],
    want: { f: { q1: 1 }, c: { count: 3 } },
  },
  {
    name: "a 74HC165 keeps the bits it shifts after a 74HC74 ends its load",
    chips: [{ ...toggle("f", "p1"), in: { ...toggle("f", "p1").in, d1: "1" } }, { id: "s", kind: "74hc165", in: { cp: "p0", "/pl": "f.q1", d0: "1" } }],
    edges: [edge(1, 1), ...pulses(0, 2)],
    want: { f: { q1: 1 }, s: { shift: 4 } },
  },
  {
    name: "a clock before the carry is enabled does not count, though the solve already shows the carry high",
    chips: [counter("a", { a: "1", b: "1", c: "1", d: "1", ent: "p3" }), counter("b", { clk: "p2", ent: "a.rco", "/load": "1" })],
    edges: [...pulses(0, 1, 500), ...pulses(2, 1), edge(3, 1)],
    want: { a: { count: 15 }, b: { count: 0 } },
  },
  {
    name: "an output enabled in the step that then drops it still clocks a 74LS161 once",
    chips: [
      { id: "s", kind: "74hc595", in: { srclk: "p0", rclk: "p1", ser: "p2", "/oe": "p3", "/srclr": "1" } },
      { id: "pull", kind: "resistor", in: { a: "s.qa" }, params: { resistance: 10e3 } },
      counter("u", { clk: "s.qa", "/load": "1" }),
    ],
    // QA stores a 1 while /OE is high. Then /OE falls and QA stores a 0, with no wait between.
    edges: [edge(3, 1), edge(2, 1), ...pulses(0, 1), ...pulses(1, 1), edge(2, 0), ...pulses(0, 1, 500), edge(3, 0), ...pulses(1, 1)],
    want: { s: { latch: 2 }, u: { count: 1 } },
  },
  {
    name: "a count the solver clocked, cleared by the board before the next chip saw it, still clocks that chip once",
    chips: [
      { id: "g", kind: "74ls04", in: { "1a": "p0" } },
      counter("a", { clk: "g.1y", "/clr": "p1", "/load": "1" }),
      counter("b", { clk: "a.qa", "/load": "1" }),
    ],
    edges: [edge(0, 1), edge(1, 1, 300), edge(0, 0, 300), edge(1, 0)],
    want: { a: { count: 0 }, b: { count: 1 } },
  },
];

/** Seeded (mulberry32), so a failing circuit can be built again from its number. */
function random(seed: number): { int: (n: number) => number; pick: <T>(from: readonly T[]) => T } {
  let a = seed * 0x9e3779b9;
  const next = (): number => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 2 ** 32;
  };
  const int = (n: number): number => Math.floor(next() * n);
  return { int, pick: (from) => from[int(from.length)]! };
}

/** Each kind's clocks, its data and enable inputs, and its direct (asynchronous) inputs with the level that leaves it running. */
const RANDOM_KINDS: Record<string, { clocks: string[]; data: string[]; direct: Record<string, "0" | "1"> }> = {
  "74ls161": { clocks: ["clk"], data: ["a", "b", "c", "d", "/load", "enp", "ent"], direct: { "/clr": "1" } },
  "74ls173": { clocks: ["clk"], data: ["d1", "d2", "d3", "d4", "g1", "g2"], direct: { "/clr": "0" } },
  "74hc74": { clocks: ["clk1", "clk2"], data: ["d1", "d2"], direct: { clr1_n: "1", pre1_n: "1", clr2_n: "1", pre2_n: "1" } },
  "74hc165": { clocks: ["cp"], data: ["ds", "d0", "d3", "d7"], direct: { "/pl": "1" } },
  "74hc595": { clocks: ["srclk", "rclk"], data: ["ser"], direct: { "/srclr": "1" } },
  "cd4017": { clocks: ["clk"], data: ["clkinh"], direct: { reset: "0" } },
};

/**
 * Two to five chips, each fed by the board and by the chips before it. No
 * input changes at the instant of a clock it matters to, on hardware a
 * race: a chip clocked by another takes its other inputs from the board and
 * the rails, a 74HC595's two clocks never come from two outputs, and a
 * direct input fed by a chip goes only to a chip the board clocks.
 */
function randomChips(seed: number): { chips: Chip[]; edges: Edge[] } {
  const { int, pick } = random(seed);
  const chips: Chip[] = [];
  const outputs: string[] = [];
  for (let n = 2 + int(4), i = 0; i < n; i++) {
    const kind = pick(Object.keys(RANDOM_KINDS));
    const { clocks, data, direct } = RANDOM_KINDS[kind]!;
    const id = `c${i}`;
    const chained = i > 0 && int(4) > 0;
    const inputs: Record<string, string> = {};
    for (const pin of clocks) inputs[pin] = chained ? pick(outputs) : `p${int(2)}`;
    if (kind === "74hc595" && chained) inputs.rclk = pick([inputs.srclk!, "p0", "0"]);
    for (const pin of data) {
      const from = int(10);
      inputs[pin] = from < 4 ? pick(["0", "1"]) : from < 8 || chained || i === 0 ? `p${2 + int(4)}` : pick(outputs);
    }
    if (kind === "74hc74") for (const n of [1, 2]) if (int(2) === 0) inputs[`d${n}`] = `${id}.q${n}_n`;
    if (kind === "74ls161" && int(2) === 0) Object.assign(inputs, { "/load": "1", enp: "1", ent: "1" });
    for (const [pin, idle] of Object.entries(direct)) {
      const from = int(8);
      inputs[pin] = from === 0 ? `p${2 + int(4)}` : from === 1 && !chained && i > 0 ? pick(outputs) : idle;
    }
    chips.push({ id, kind, in: inputs });
    outputs.push(...OUTPUTS[kind]!.map((pin) => `${id}.${pin}`));
  }
  const levels = Array.from({ length: PIN_COUNT }, () => 0);
  const edges = Array.from({ length: 30 + int(40) }, () => {
    const pin = int(3) > 0 ? int(2) : 2 + int(4);
    levels[pin] = 1 - levels[pin]!;
    return edge(pin, levels[pin] as 0 | 1, pick([0, 0, 0, 3, 40, 150]));
  });
  spaceFromChainedClocks(chips, edges);
  return { chips, edges };
}

/** CD4017 clock to decoded out at 5 V, the maximum (TI SCHS027C): the slowest stage in these chains. */
const STAGE_DELAY_US = 0.65;

/**
 * A chip clocked by another chip is clocked a propagation delay after the
 * board's write, so a board write on one of its inputs inside that time is a
 * race on hardware, and the reference here (sources, no delays) has no answer
 * for it. This lengthens the wait before such a write to the chain's maximum
 * delay; it does not loosen what is compared. What the core does inside the
 * delay is pinned by test/core/chain-clock-timing.test.ts (seed 40). One
 * write that both clocks the chain and moves an input is left as it is.
 */
function spaceFromChainedClocks(chips: Chip[], edges: Edge[]): void {
  const byId = new Map(chips.map((chip) => [chip.id, chip]));
  const source = (from: string): Chip | undefined => byId.get(from.split(".")[0]!);
  /** The board pins whose edges can move `chip`'s outputs, and the stages from the board to them. */
  const movedBy = (chip: Chip, seen: Set<Chip>): { pins: string[]; stages: number } => {
    seen.add(chip);
    const { clocks, direct } = RANDOM_KINDS[chip.kind]!;
    const pins: string[] = [];
    let stages = 1;
    for (const name of [...clocks, ...Object.keys(direct), "clkinh"]) {
      const from = chip.in[name];
      if (from === undefined) continue;
      const upstream = source(from);
      if (!upstream) pins.push(from);
      else if (!seen.has(upstream)) {
        const up = movedBy(upstream, seen);
        pins.push(...up.pins);
        stages = Math.max(stages, up.stages + 1);
      }
    }
    return { pins, stages };
  };
  for (let j = 1; j < edges.length; j++) {
    const written = `p${edges[j]!.pin}`;
    for (const chip of chips) {
      if (!Object.values(chip.in).includes(written)) continue;
      for (const clock of RANDOM_KINDS[chip.kind]!.clocks) {
        const upstream = source(chip.in[clock]!);
        if (!upstream || upstream === chip) continue;
        const { pins, stages } = movedBy(upstream, new Set([chip]));
        const need = STAGE_DELAY_US * stages;
        let since = 0;
        for (let i = j - 1; i >= 0 && since < need; i--) {
          since += 0.125 + edges[i]!.waitUs; // sbi / cbi, then the wait
          if (since < need && pins.includes(`p${edges[i]!.pin}`)) {
            edges[j - 1] = { ...edges[j - 1]!, waitUs: Math.max(edges[j - 1]!.waitUs, Math.ceil(need)) };
          }
        }
      }
    }
  }
}

describe("a chip clocked by a chip an Uno clocks", () => {
  for (const { name, chips, edges, want } of cases) {
    it(name, () => {
      expect(held(onSources(chips, edges), chips)).toMatchObject(want);
      for (const h of [100e-6, 7e-6, 1e-6]) {
        expect(held(onUno(chips, edges, h), chips), `stepping ${h * 1e6} us`).toMatchObject(want);
        expect(held(onUno([...chips].reverse(), edges, h), chips), `reversed, stepping ${h * 1e6} us`).toMatchObject(want);
      }
      const adaptive = onAdaptiveSteps(unoCircuit(chips, edges), duration(edges) + 1e-3);
      expect(held(adaptive, chips), "adaptive steps").toMatchObject(want);
    });
  }

  it("a 74HC595 output that raises a 28C256's /WE writes once", () => {
    // The first write of the unlock sequence, AA to 5555. Written twice, the second reads as a wrong second write and starts it over.
    const bits = (prefix: string, count: number, value: number): Array<[string, string]> =>
      Array.from({ length: count }, (_, i) => [`${prefix}${i}`, String((value >> i) & 1)]);
    const chips: Chip[] = [
      { id: "s", kind: "74hc595", in: { srclk: "p0", rclk: "p1", ser: "1", "/srclr": "1" } },
      { id: "rom", kind: "28c256", in: { ...Object.fromEntries([...bits("a", 15, 0x5555), ...bits("io", 8, 0xaa)]), "/oe": "1", "/we": "s.qa" } },
    ];
    // EDGEIC5: past the 28C256's 5 ms power-on delay first (p0 is already low, so the lead-in moves nothing).
    const lead = EEPROM_POWER_ON_DELAY_S + 1e-4;
    const edges = [edge(0, 0, lead * 1e6), ...pulses(0, 1), ...pulses(1, 1)];
    const unlockStep = (engine: SimEngine): number | undefined => engine.saveState().eeproms.get("rom")?.sdpStep;
    expect(unlockStep(onSources(chips, edges, lead))).toBe(1);
    for (const h of [100e-6, 7e-6, 1e-6]) expect(unlockStep(onUno(chips, edges, h)), `stepping ${h * 1e6} us`).toBe(1);
  });

  it("random chains hold what the same chips hold when each edge is solved on its own", () => {
    const seeds = Number(process.env.CHAIN_SEEDS ?? 40);
    const wrong: string[] = [];
    for (let seed = 1; seed <= seeds; seed++) {
      const { chips, edges } = randomChips(seed);
      const want = JSON.stringify(held(onSources(chips, edges), chips));
      for (const h of [100e-6, 13e-6]) {
        for (const order of [chips, [...chips].reverse()]) {
          const got = JSON.stringify(held(onUno(order, edges, h), chips));
          if (got !== want) wrong.push(`seed ${seed}, ${h * 1e6} us${order === chips ? "" : ", reversed"}: ${got}, want ${want}`);
        }
      }
    }
    expect(wrong).toEqual([]);
  });

  it("random chains hold the same with capacitors on some of their clock wires, which the solver then clocks", () => {
    const seeds = Number(process.env.CHAIN_SEEDS ?? 15);
    const wrong: string[] = [];
    for (let seed = 1; seed <= seeds; seed++) {
      const { chips, edges } = randomChips(seed);
      const { int, pick } = random(seed + 7e6);
      const clocks = new Set(chips.flatMap(({ kind, in: inputs }) => RANDOM_KINDS[kind]!.clocks.map((pin) => inputs[pin]!)));
      // Small enough for the shortest pulse, two instructions, to charge.
      const capacitance = pick([10e-12, 47e-12, 100e-12]);
      const capacitors = [...clocks, `p${2 + int(4)}`].filter((net) => net !== "0" && int(3) > 0)
        .map((net, i): Chip => ({ id: `cap${i}`, kind: "capacitor", in: { a: net }, params: { capacitance } }));
      const all = [...chips, ...capacitors];
      const want = JSON.stringify(held(onSources(all, edges), chips));
      const check = (engine: SimEngine, how: string): void => {
        const got = JSON.stringify(held(engine, chips));
        if (got !== want) wrong.push(`seed ${seed}, ${how}: ${got}, want ${want}`);
      };
      for (const h of [100e-6, 13e-6]) check(onUno(all, edges, h), `${h * 1e6} us`);
      check(onAdaptiveSteps(unoCircuit(all, edges), duration(edges) + 1e-3), "adaptive steps");
    }
    expect(wrong).toEqual([]);
  });
});
