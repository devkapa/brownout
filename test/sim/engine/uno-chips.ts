/**
 * Chips on an Uno whose program makes a list of edges on D8 to D13, for tests that count what a clocked chip does with
 * each edge: the circuit, the program's machine code, and what the chips hold afterwards.
 */
import { expect } from "vitest";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { HeadlessRunner } from "../../../src/host/headless.js";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { avrRunningEngine, passAvrStartUp } from "../../helpers/avr-running-engine.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const PINS: Record<string, string[]> = {
  "74ls161": ["/clr", "clk", "a", "b", "c", "d", "enp", "gnd", "/load", "ent", "qd", "qc", "qb", "qa", "rco", "vcc"],
  "74ls173": ["m", "n", "q1", "q2", "q3", "q4", "clk", "gnd", "g1", "g2", "d4", "d3", "d2", "d1", "/clr", "vcc"],
  "74hc74": ["clr1_n", "d1", "clk1", "pre1_n", "q1", "q1_n", "gnd", "q2_n", "q2", "pre2_n", "clk2", "d2", "clr2_n", "vcc"],
  "74hc165": ["/pl", "cp", "d4", "d5", "d6", "d7", "/q7", "gnd", "q7", "ds", "d0", "d1", "d2", "d3", "cp_inh", "vcc"],
  "74hc595": ["qb", "qc", "qd", "qe", "qf", "qg", "qh", "gnd", "qh2", "/srclr", "srclk", "rclk", "/oe", "ser", "qa", "vcc"],
  "cd4017": ["q5", "q1", "q0", "q2", "q6", "q7", "q3", "gnd", "q8", "q4", "q9", "co", "clkinh", "clk", "reset", "vcc"],
  "74ls04": ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"],
  "resistor": ["a", "b"],
  "capacitor": ["a", "b"],
  "nmos": ["d", "g", "s"],
  "bjt_npn": ["c", "b", "e"],
  "lm393": ["1", "2", "3", "4", "5", "6", "7", "8"],
  "28c16": ["a7", "a6", "a5", "a4", "a3", "a2", "a1", "a0", "io0", "io1", "io2", "gnd", "io3", "io4", "io5", "io6", "io7", "/ce", "a10", "/oe", "/we", "a9", "a8", "vcc"],
  "28c256": ["a14", "a12", "a7", "a6", "a5", "a4", "a3", "a2", "a1", "a0", "io0", "io1", "io2", "gnd", "io3", "io4", "io5", "io6", "io7", "/ce", "a10", "/oe", "a11", "a9", "a8", "a13", "/we", "vcc"],
};

/**
 * A chip's inputs, each from "0", "1", a board pin "p0" to "p5" (the Uno's
 * D8 to D13), or another chip's output "id.pin". Inputs left out are low.
 */
export interface Chip { id: string; kind: string; in: Record<string, string>; params?: Component["params"] }

export const OUTPUTS: Record<string, string[]> = {
  "74ls161": ["qa", "qb", "qc", "qd", "rco"],
  "74ls173": ["q1", "q2", "q3", "q4"],
  "74hc74": ["q1", "q1_n", "q2", "q2_n"],
  "74hc165": ["q7", "/q7"],
  "74hc595": ["qa", "qb", "qc", "qd", "qe", "qf", "qg", "qh", "qh2"],
  "cd4017": ["q0", "q1", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "co"],
  "74ls04": ["1y", "2y", "3y", "4y", "5y", "6y"],
  "resistor": [], "capacitor": [], "nmos": ["d"], "bjt_npn": [], "lm393": ["1", "7"], "28c16": [], "28c256": [],
};

/** One edge: the board pin moved, its level, and how long the program waits after it. `also` moves in the same port write. */
export interface Edge { pin: number; level: 0 | 1; waitUs: number; also?: { pin: number; level: 0 | 1 } }
export const edge = (pin: number, level: 0 | 1, waitUs = 0): Edge => ({ pin, level, waitUs });
export const pulses = (pin: number, n: number, waitUs = 0): Edge[] =>
  Array.from({ length: n }, () => [edge(pin, 1), edge(pin, 0, waitUs)]).flat();

export const PIN_COUNT = 6;
export const wire = (from: string, fromPin: string, to: string, toPin: string): Wire =>
  ({ from_component: from, from_pin: fromPin, to_component: to, to_pin: toPin });

/** `source` gives the component and pin that holds a rail ("0", "1") or a board pin. */
export function chipParts(chips: Chip[], source: (name: string) => [string, string]): SimCircuit {
  const components: Component[] = [];
  const wires: Wire[] = [];
  for (const chip of chips) {
    components.push({ id: chip.id, kind: chip.kind, pins: PINS[chip.kind]!.map((id) => ({ id })), params: chip.params ?? {} });
    for (const pin of PINS[chip.kind]!) {
      if (OUTPUTS[chip.kind]!.includes(pin) || pin.startsWith("io") && chip.in[pin] === undefined) continue;
      const from = pin === "vcc" ? "1" : pin === "gnd" ? "0" : chip.in[pin] ?? "0";
      const dot = from.indexOf(".");
      const [id, out] = dot > 0 ? [from.slice(0, dot), from.slice(dot + 1)] : source(from);
      wires.push(wire(id, out, chip.id, pin));
    }
  }
  return { components, wires };
}

/** Intel HEX of a program that makes `edges` on port B, all low at first, and then halts. */
function hex(edges: Edge[]): string {
  const words = [0xe30f, 0xb904]; // ldi r16, 0x3f; out DDRB, r16
  let port = 0;
  const set = (pin: number, level: 0 | 1): void => void (port = level ? port | (1 << pin) : port & ~(1 << pin));
  for (const { pin, level, waitUs, also } of edges) {
    set(pin, level);
    if (also) {
      set(also.pin, also.level);
      words.push(0xe010 | ((port & 0xf0) << 4) | (port & 0xf), 0xb915); // ldi r17, port; out PORTB, r17
    } else words.push((level ? 0x9a28 : 0x9828) | pin); // sbi / cbi PORTB, pin
    if (waitUs > 0) {
      const loops = waitUs * 4; // four cycles each at 16 MHz
      words.push(0xe000 | ((loops & 0xf0) << 4) | 0x80 | (loops & 0xf), 0xe000 | ((loops >> 4) & 0xf00) | 0x90 | ((loops >> 8) & 0xf));
      words.push(0x9701, 0xf7f1); // sbiw r24, 1; brne back
    }
  }
  words.push(0xcfff);
  const bytes = words.flatMap((word) => [word & 0xff, word >> 8]);
  const lines: string[] = [];
  for (let at = 0; at < bytes.length; at += 16) {
    const data = bytes.slice(at, at + 16);
    const record = [data.length, at >> 8, at & 0xff, 0, ...data];
    lines.push(":" + [...record, -record.reduce((sum, b) => sum + b, 0) & 0xff].map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(""));
  }
  return [...lines, ":00000001FF", ""].join("\n");
}

/** The chips on an Uno. Pull-downs hold the board pins low until the program drives them. */
export function unoCircuit(chips: Chip[], edges: Edge[]): SimCircuit {
  const { components, wires } = chipParts(chips, (name) =>
    name === "0" ? ["uno", "gnd"] : name === "1" ? ["uno", "5v"] : ["uno", `d${8 + Number(name[1])}`]);
  components.unshift({ id: "uno", kind: "arduino_uno", pins: cloneArduinoUnoPins().map(({ id }) => ({ id })), params: { vcc: 5, hex: hex(edges), usb_power: 1 } });
  for (let pin = 0; pin < PIN_COUNT; pin++) {
    components.push({ id: `pd${pin}`, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 10e3 } });
    wires.push(wire("uno", `d${8 + pin}`, `pd${pin}`, "a"), wire("uno", "gnd", `pd${pin}`, "b"));
  }
  return { components, wires };
}

/** What the chips hold, without the input levels they last saw. */
export function held(engine: SimEngine, chips: Chip[]): Record<string, unknown> {
  return Object.fromEntries(chips.map(({ id }) =>
    [id, Object.fromEntries(Object.entries(engine.getIcState(id) ?? {}).filter(([key]) => !key.startsWith("last")))]));
}

export const duration = (edges: Edge[]): number => edges.reduce((sum, { waitUs }) => sum + (waitUs + 0.5) * 1e-6, 20e-6);

export function onUno(chips: Chip[], edges: Edge[], h: number): SimEngine {
  const engine = avrRunningEngine();
  engine.load(unoCircuit(chips, edges));
  for (let i = 0, steps = Math.ceil(duration(edges) / h) + 12; i < steps; i++) {
    engine.step(h);
    expect(engine.lastConverged).toBe(true);
  }
  return engine;
}

/** A 74LS161 counting on p0 with /LOAD on p1 (raise p1 to count) and `data` on its inputs. */
export const counter = (id: string, over: Record<string, string> = {}): Chip =>
  ({ id, kind: "74ls161", in: { clk: "p0", "/clr": "1", "/load": "p1", enp: "1", ent: "1", ...over } });
/** Half a 74HC74 that toggles on each rise of `clk`. */
export const toggle = (id: string, clk: string, over: Record<string, string> = {}): Chip =>
  ({ id, kind: "74hc74", in: { clk1: clk, d1: `${id}.q1_n`, clr1_n: "1", pre1_n: "1", clr2_n: "1", pre2_n: "1", ...over } });

/** The same circuit in the steps a host that adapts them takes. */
export function onAdaptiveSteps(circuit: SimCircuit, durationS: number): SimEngine {
  const runner = new HeadlessRunner();
  runner.load(circuit);
  passAvrStartUp(runner.engine);
  runner.run({ durationS });
  return runner.engine;
}
