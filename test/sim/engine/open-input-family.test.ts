/**
 * An IC input with nothing driving it reads by its logic family, and a
 * breadboard does not change that.
 *
 * - Bipolar TTL (74LS): an open input reads HIGH. The input transistor's
 *   emitter sources current out of the pin, so an open one sits at about
 *   1.4 V and the gate sees a 1 (TI SDLA010, "Designing with Logic":
 *   an open TTL input acts as a logic high).
 * - CMOS (74HC, CD4000): an open input is undefined. The gate is a bare
 *   oxide with no pull-up or pull-down, and it drifts with leakage and
 *   coupling (TI SCBA004, "Implications of Slow or Floating CMOS Inputs").
 *   The 74HC74's /CLR and /PRE and the CD4017's RESET and CLK INH have no
 *   on-chip pull resistor, so none of them resolves to an inactive level.
 * - Strip contacts are passive copper. A pin alone on a strip is as open as a
 *   pin in mid-air, so a chip reads the same seated or loose.
 */
import { describe, expect, it } from "vitest";
import defaultParts from "../../../src/parts/default-parts.json" with { type: "json" };
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { SimEngine } from "../../../src/sim/engine/sim-engine.js";
import { IC_OPEN_HIGH_PINS } from "../../../src/sim/engine/digital.js";
import { breadboardToSimCircuit } from "../../helpers/circuit/breadboard.js";
import type { Circuit } from "../../../src/circuit/types.js";

type Component = SimCircuit["components"][number];

const wire = (fc: string, fp: string, tc: string, tp: string): SimCircuit["wires"][number] => ({
  from_component: fc,
  from_pin: fp,
  to_component: tc,
  to_pin: tp,
});

const supply = (): Component => ({
  id: "vcc",
  kind: "voltage_source",
  position: { x: 0, y: 0 },
  rotation: 0,
  pins: [{ id: "pos" }, { id: "neg" }],
  params: { voltage: 5 },
});

/** A 74HC74 as the editor places it: pin offsets put it across the centre
 *  channel of a breadboard at (40, 120) when the chip sits at (756, 290). */
function hc74(): Component {
  const top = ["vcc", "clr2_n", "d2", "clk2", "pre2_n", "q2", "q2_n"];
  const bottom = ["clr1_n", "d1", "clk1", "pre1_n", "q1", "q1_n", "gnd"];
  return {
    id: "F",
    kind: "74hc74",
    catalogUid: "ic-74hc74",
    position: { x: 756, y: 290 },
    rotation: 0,
    pins: [
      ...bottom.map((id, i) => ({ id, offset: { x: 8 + 19 * i, y: 55 } })),
      ...top.map((id, i) => ({ id, offset: { x: 8 + 19 * i, y: 0 } })),
    ],
    params: { vcc: 5 },
  } as Component;
}

/** /CLR1 tied high, D1 and CLK1 low, /PRE1 left open. Q1 starts low and only
 *  a /PRE assertion can set it. The second flip-flop is tied off. */
function hc74OpenPreset(): SimCircuit {
  return {
    components: [hc74(), supply()],
    wires: [
      wire("vcc", "pos", "F", "vcc"),
      wire("vcc", "neg", "F", "gnd"),
      wire("vcc", "pos", "F", "clr1_n"),
      wire("vcc", "neg", "F", "d1"),
      wire("vcc", "neg", "F", "clk1"),
      wire("vcc", "pos", "F", "clr2_n"),
      wire("vcc", "pos", "F", "pre2_n"),
      wire("vcc", "neg", "F", "d2"),
      wire("vcc", "neg", "F", "clk2"),
    ],
  };
}

function onBreadboard(circuit: SimCircuit): SimCircuit {
  const board = {
    id: "bb-1",
    kind: "breadboard",
    catalogUid: "breadboard-830",
    position: { x: 40, y: 120 },
    rotation: 0,
    pins: [],
    params: { points: 830, rails: 1 },
  };
  const withBoard = { ...circuit, components: [board, ...circuit.components] } as unknown as Circuit;
  return breadboardToSimCircuit(withBoard) as unknown as SimCircuit;
}

/** 74LS00 gate 1: 1A tied high, 1B open. 1Y = NAND(1, 1B). */
function ls00OpenInput(): SimCircuit {
  const ids = ["1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3a", "3b", "4y", "4a", "4b", "vcc"];
  return {
    components: [
      { id: "u1", kind: "74ls00", position: { x: 0, y: 0 }, rotation: 0, pins: ids.map((id) => ({ id })), params: {} },
      supply(),
    ],
    wires: [wire("vcc", "pos", "u1", "vcc"), wire("vcc", "neg", "u1", "gnd"), wire("vcc", "pos", "u1", "1a")],
  };
}

const ls00 = (id: string): Component => ({
  id,
  kind: "74ls00",
  position: { x: 0, y: 0 },
  rotation: 0,
  pins: ["1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3a", "3b", "4y", "4a", "4b", "vcc"].map((p) => ({ id: p })),
  params: {},
});

const hc14 = (id: string): Component => ({
  id,
  kind: "74hc14",
  position: { x: 0, y: 0 },
  rotation: 0,
  pins: ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"].map((p) => ({ id: p })),
  params: {},
});

const powered = (...ids: string[]) => ids.flatMap((id) => [wire("vcc", "pos", id, "vcc"), wire("vcc", "neg", id, "gnd")]);

/** One reading of `key` per 10 ms floating-noise bucket over `seconds`. */
function trace(circuit: SimCircuit, key: string, seconds = 1): number[] {
  return traces(circuit, [key], seconds)[0]!;
}

/** `trace` for several keys from one run. */
function traces(circuit: SimCircuit, keys: string[], seconds = 1): number[][] {
  const engine = new SimEngine();
  engine.load(circuit);
  const out: number[][] = keys.map(() => []);
  for (let i = 0; i < seconds * 100; i++) {
    engine.step(1e-2);
    keys.forEach((key, k) => out[k]!.push(engine.digitalState[key] ?? -1));
  }
  return out;
}

describe("open IC inputs read by logic family", () => {
  it("only bipolar-TTL parts have open-high pins, so the map and its comment agree", () => {
    const familyOf = (kind: string): string =>
      (defaultParts as { parts: Array<{ kind: string; electrical_specs?: { logic_family?: string } }> }).parts
        .find((p) => p.kind === kind)?.electrical_specs?.logic_family ?? "";
    for (const kind of Object.keys(IC_OPEN_HIGH_PINS)) {
      expect(familyOf(kind), kind).toBe("LS-TTL");
    }
    expect(IC_OPEN_HIGH_PINS["74hc74"]).toBeUndefined();
    expect(IC_OPEN_HIGH_PINS.cd4511).toBeUndefined();
    expect(IC_OPEN_HIGH_PINS.cd4017).toBeUndefined();
  });

  it("a 74LS00 with an open input reads it high in every 10 ms bucket", () => {
    const y = trace(ls00OpenInput(), "u1/1y", 0.5);
    expect(new Set(y)).toEqual(new Set([0]));
  });

  it("a 74HC74's open /PRE is undefined: it does not sit at its inactive level", () => {
    const q = trace(hc74OpenPreset(), "F/q1");
    expect(q).toContain(1);
  });

  it("a 74HC74 reads its open /PRE the same seated on a breadboard as loose", () => {
    const seated = onBreadboard(hc74OpenPreset());
    // The board adds no wire to the lone /PRE1 strip.
    expect(seated.wires.some((w) => (w.from_component === "F" && w.from_pin === "pre1_n") || (w.to_component === "F" && w.to_pin === "pre1_n"))).toBe(false);
    expect(trace(seated, "F/q1")).toEqual(trace(hc74OpenPreset(), "F/q1"));
  });
});

describe("an undriven net of IC inputs reads like a lone open pin", () => {
  it("two 74LS00 inputs wired only to each other read HIGH in every bucket", () => {
    // u1.1a <-> u2.1a and nothing else; each gate's other input tied HIGH.
    const circuit: SimCircuit = {
      components: [ls00("u1"), ls00("u2"), supply()],
      wires: [
        ...powered("u1", "u2"),
        wire("vcc", "pos", "u1", "1b"),
        wire("vcc", "pos", "u2", "1b"),
        wire("u1", "1a", "u2", "1a"),
      ],
    };
    const [y1, y2] = traces(circuit, ["u1/1y", "u2/1y"], 0.5);
    expect(new Set(y1)).toEqual(new Set([0]));
    expect(new Set(y2)).toEqual(new Set([0]));
  });

  it("two 74HC14 inputs wired only to each other float together: one verdict, not pinned", () => {
    const circuit: SimCircuit = {
      components: [hc14("u1"), supply()],
      wires: [...powered("u1"), wire("u1", "1a", "u1", "2a")],
    };
    const [y1, y2] = traces(circuit, ["u1/1y", "u1/2y"]);
    expect(y1).toEqual(y2);
    expect(new Set(y1)).toEqual(new Set([0, 1]));
  });

  it("a 74HC14 input sharing an undriven net with a 74LS00 input reads HIGH: the TTL input pulls it up", () => {
    const circuit: SimCircuit = {
      components: [ls00("u1"), hc14("u2"), supply()],
      wires: [...powered("u1", "u2"), wire("vcc", "pos", "u1", "1b"), wire("u1", "1a", "u2", "1a")],
    };
    const [ls, hc] = traces(circuit, ["u1/1y", "u2/1y"], 0.5);
    expect(new Set(ls)).toEqual(new Set([0]));
    expect(new Set(hc)).toEqual(new Set([0]));
  });

  it("a resistor to ground drives the net: the inputs read LOW", () => {
    const circuit: SimCircuit = {
      components: [
        ls00("u1"),
        ls00("u2"),
        supply(),
        { id: "r1", kind: "resistor", position: { x: 0, y: 0 }, rotation: 0, pins: [{ id: "a" }, { id: "b" }], params: { resistance: 100 } },
      ],
      wires: [
        ...powered("u1", "u2"),
        wire("vcc", "pos", "u1", "1b"),
        wire("vcc", "pos", "u2", "1b"),
        wire("u1", "1a", "u2", "1a"),
        wire("u1", "1a", "r1", "a"),
        wire("r1", "b", "vcc", "neg"),
      ],
    };
    const [y1] = traces(circuit, ["u1/1y"], 0.2);
    expect(new Set(y1)).toEqual(new Set([1]));
  });
});
