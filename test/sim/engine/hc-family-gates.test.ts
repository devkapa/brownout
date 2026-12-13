/**
 * HC: the 74HC logic family (74HC00/02/04/08/32/86/283) and the 7402 quad NOR (74LS02, 74HC02) on the classic engine,
 * from their catalog parts (the 7402's pin 1 is 1Y, not 1A: TI SDLS027 / SCLS076G pinout).
 *
 * Function tables: TI SN74HC00/02/04/08/32/86, CD74HC283 and SN74LS02. Each quad gate takes all four input
 * combinations at once (gate g gets combination g). An HC input reads 1.2 V as LOW (VIL 0.3 VCC); an HC output into
 * 1 k to ground holds 5 x 1000 / 1050 V (50 ohm: VOH 4.3 V typ at -4 mA, VCC 4.5 V).
 */
import { describe, expect, it } from "vitest";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { SimEngine } from "../../../src/sim/engine/sim-engine.js";
import defaultParts from "../../../src/parts/default-parts.json" with { type: "json" };

type Comp = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

function wire(fc: string, fp: string, tc: string, tp: string): Wire {
  return { from_component: fc, from_pin: fp, to_component: tc, to_pin: tp };
}

function netVoltage(engine: SimEngine, componentId: string, pinId: string): number {
  const net = engine.nets.find((n) => n.pins.some(([cid, pid]) => cid === componentId && pid === pinId));
  if (!net) throw new Error(`No net found for ${componentId}.${pinId}`);
  return engine.getNetV()[net.id] ?? 0;
}

function chip(kind: string): Comp {
  const part = defaultParts.parts.find((p) => p.kind === kind);
  if (!part) throw new Error(`no catalog part for ${kind}`);
  return { id: "u1", kind, position: { x: 0, y: 0 }, rotation: 0, pins: part.pin_layout.map((p) => ({ id: p.id })), params: {} };
}

/** A powered chip with each listed pin tied to VCC (1), GND (0) or a 1.2 V source ("1v2"), plus optional extra parts. */
function circuit(kind: string, levels: Record<string, 0 | 1 | "1v2">, extra: Comp[] = [], extraWires: Wire[] = []): SimCircuit {
  const components: Comp[] = [
    chip(kind),
    { id: "vcc", kind: "voltage_source", position: { x: 0, y: 0 }, rotation: 0, pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } },
    { id: "v12", kind: "voltage_source", position: { x: 0, y: 0 }, rotation: 0, pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 1.2 } },
    ...extra,
  ];
  const wires: Wire[] = [wire("vcc", "pos", "u1", "vcc"), wire("vcc", "neg", "u1", "gnd"), wire("v12", "neg", "vcc", "neg"), ...extraWires];
  for (const [pin, level] of Object.entries(levels)) {
    wires.push(level === "1v2" ? wire("v12", "pos", "u1", pin) : wire("vcc", level ? "pos" : "neg", "u1", pin));
  }
  return { components, wires };
}

function run(c: SimCircuit): SimEngine {
  const engine = new SimEngine();
  engine.load(c);
  for (let i = 0; i < 20; i++) engine.step(1e-6);
  return engine;
}

const QUAD: Record<string, (a: boolean, b: boolean) => boolean> = {
  "74ls02": (a, b) => !(a || b),
  "74hc02": (a, b) => !(a || b),
  "74hc00": (a, b) => !(a && b),
  "74hc08": (a, b) => a && b,
  "74hc32": (a, b) => a || b,
  "74hc86": (a, b) => a !== b,
};

describe("HC quad gates: all four input combinations", () => {
  it("74LS02 quad NOR", () => checkQuad("74ls02"));
  it("74HC02 quad NOR", () => checkQuad("74hc02"));
  it("74HC00 quad NAND", () => checkQuad("74hc00"));
  it("74HC08 quad AND", () => checkQuad("74hc08"));
  it("74HC32 quad OR", () => checkQuad("74hc32"));
  it("74HC86 quad XOR", () => checkQuad("74hc86"));
});

function checkQuad(kind: string): void {
  const levels: Record<string, 0 | 1> = {};
  for (let g = 0; g < 4; g++) {
    levels[`${g + 1}a`] = g & 2 ? 1 : 0;
    levels[`${g + 1}b`] = g & 1 ? 1 : 0;
  }
  const engine = run(circuit(kind, levels));
  for (let g = 0; g < 4; g++) {
    const v = netVoltage(engine, "u1", `${g + 1}y`);
    const want = QUAD[kind]!((g & 2) !== 0, (g & 1) !== 0);
    expect(want ? v > 4.5 : v < 0.5, `${kind} ${g + 1}y = ${v} V, want ${want ? "HIGH" : "LOW"}`).toBe(true);
  }
}

describe("HC hex inverter and adder", () => {
  it("74HC04 inverts each input; 1.2 V on 5A reads LOW", () => {
    const engine = run(circuit("74hc04", { "1a": 1, "2a": 0, "3a": 1, "4a": 0, "5a": "1v2", "6a": 1 }));
    const got = [1, 2, 3, 4, 5, 6].map((g) => netVoltage(engine, "u1", `${g}y`) > 2.5);
    expect(got).toEqual([false, true, false, true, true, false]);
  });

  it("74HC283 adds 1011 + 0110 + 1 = 10010", () => {
    // A = 1011 (a4..a1), B = 0110, C0 = 1: 11 + 6 + 1 = 18 = C4 1, S 0010.
    const engine = run(circuit("74hc283", { a1: 1, a2: 1, a3: 0, a4: 1, b1: 0, b2: 1, b3: 1, b4: 0, c0: 1 }));
    const got = ["s1", "s2", "s3", "s4", "c4"].map((p) => netVoltage(engine, "u1", p) > 2.5);
    expect(got).toEqual([false, true, false, false, true]);
  });

  it("74HC00 drives 1 k to ground at 5 x 1000 / 1050 V (50 ohm output)", () => {
    const load: Comp = { id: "rl", kind: "resistor", position: { x: 0, y: 0 }, rotation: 0, pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } };
    const engine = run(circuit("74hc00", { "1a": 0, "1b": 0 }, [load], [wire("u1", "1y", "rl", "a"), wire("rl", "b", "vcc", "neg")]));
    expect(netVoltage(engine, "u1", "1y")).toBeCloseTo((5 * 1000) / 1050, 3);
  });
});
