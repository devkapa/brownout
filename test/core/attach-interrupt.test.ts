/**
 * INTR1 (release blocker 28b): attachInterrupt's first interrupt on an Uno, D2 (INT0) and D3 (INT1), every mode,
 * held to the ATmega328P datasheet (Atmel 7810D-AVR-01/15, section 12 External Interrupts, p.53-56) on the core at
 * three frame sizes (one frame, 1/60 s, 1 ms). intr_attach.ino attaches 5 ms into setup, D12 raised just before.
 * - 12.2.1 EICRA, Tables 12-1/12-2: ISC 00 low level, 01 any change, 10 falling, 11 rising; initial value 00.
 * - 12.2.3 EIFR: INTFn is set by the edge the ISC bits select, and always cleared while they select a level.
 *   attachInterrupt (arduino:avr 1.8.7 WInterrupts.c) writes EICRA, then EIMSK, and never touches EIFR. With ISC 00
 *   until that write, an edge before the attach leaves no flag: the first interrupt is the first selected edge after
 *   it, and the level the pin already has at the attach is no edge.
 * - Section 12 and 12.2.1: a low level interrupts as long as the pin is held low, so LOW with the pin already low
 *   interrupts at once, and again after every return.
 * Each interrupt toggles D13 (a 74HC04 puts it in the core's trace) and must come within RESPONSE after its edge
 * (interrupt response, the Arduino vector's prologue and the recorder: 2.6-3.7 us measured on a square's edge at a
 * known instant), none elsewhere. The input reads against the board's 0.6 Vcc read level (3.0 V, the datasheet's
 * VIH minimum), so the 1 kHz 2.5 +- 2.5 V sine crosses at asin(0.2) and pi - asin(0.2) of each period and the
 * triangle (0 V at t = 0, 5 V at 0.5 ms) at 0.3 and 0.7 ms; the 125 Hz square is high in the first half of each 8 ms.
 *
 * Classic met every expectation here when probed (devolt ship-logs/intr/probe-6.summary), so it is no reference.
 * The core cases still wrong are `it.fails`, with the reason. D12's edge just before the attach makes the core give
 * the board every input's level there, which hides the stale-level first interrupt INTR1 found (a sketch with no
 * output edge before its attach: devolt ship-logs/intr/NOTES.md); this file pins the datasheet behaviour around it.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import "../setup/register-mcu-modules.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/intr_attach.hex"), "utf-8");
const MODES = ["LOW", "CHANGE", "FALLING", "RISING"] as const;
type Mode = (typeof MODES)[number];

function circuit(mode: Mode, pin: "d2" | "d3", input: string): SimCircuit {
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    { id: "U1", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((p) => ({ id: p.id })), params: { vcc: 5, hex: HEX, usb_power: 1 } } as Component,
    part("rg", "resistor", ["a", "b"], { resistance: 1000 }),
    // A 74HC04 shows D13 and D12 in the core's digital trace (g/1y, g/2y, inverted).
    part("g", "74hc04", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]),
  ];
  const wires = [w("U1", "gnd", "vcc", "neg"), w("rg", "b", "U1", pin), w("g", "vcc", "vcc", "pos"), w("g", "gnd", "vcc", "neg"), w("g", "1a", "U1", "d13"), w("g", "2a", "U1", "d12"), w("g", "3a", "U1", "d7")];
  const isc = MODES.indexOf(mode);
  if (!(isc & 1)) wires.push(w("U1", "d4", "vcc", "neg"));
  if (!(isc & 2)) wires.push(w("U1", "d5", "vcc", "neg"));
  if (pin === "d3") wires.push(w("U1", "d6", "vcc", "neg"));
  const gen = (g: Record<string, number | string>) => {
    comps.push(part("gen", "signal_gen", ["pos", "neg"], { amplitude: 2.5, offset: 2.5, rSource: 0, ...g }));
    wires.push(w("gen", "neg", "vcc", "neg"), w("gen", "pos", "rg", "a"));
  };
  if (input === "past edge") gen({ waveform: "square", frequency: 125 });
  else if (input === "idle high") wires.push(w("rg", "a", "vcc", "pos"));
  else if (input === "idle low") wires.push(w("rg", "a", "vcc", "neg"));
  else if (input === "sine") gen({ waveform: "sine", frequency: 1000 });
  else if (input === "triangle") gen({ waveform: "triangle", frequency: 1000 });
  else if (input === "tone pin") wires.push(w("rg", "a", "U1", "d7"));
  else throw new Error(input);
  return { components: comps, wires };
}


type Seen = { attach: number; d13: number[]; d7: number[] };

/** The core over T in frames of `frame`: D12's rise (the attach), and D13's and D7's edges after it. */
function core(c: SimCircuit, T: number, frame: number): Seen {
  const e = new CoreEngine();
  e.load(c);
  e.enableTrace(true);
  e.clearTrace();
  for (let t = 0; t < T - 1e-12; ) e.advance((t = Math.min(T, t + frame)));
  const tr = e.readTrace();
  const attach = tr.find((x) => x.key === "g/2y" && x.value === 0)?.t ?? NaN;
  return { attach, d13: tr.filter((x) => x.key === "g/1y" && x.t > attach).map((x) => x.t), d7: tr.filter((x) => x.key === "g/3y" && x.t > attach).map((x) => x.t) };
}

const T = AVR_START_UP_S + 0.025;
const RESPONSE = 6e-6;

/** The input's crossings of 3.0 V in (from, to) with their direction; for the tone, the board's own D7 edges. */
function edges(input: string, from: number, to: number, d7: number[]): { t: number; rising: boolean }[] {
  const out: { t: number; rising: boolean }[] = [];
  const periodic = (period: number, rise: number, fall: number) => {
    for (let k = Math.floor(from / period); k * period < to; k++) out.push({ t: k * period + rise, rising: true }, { t: k * period + fall, rising: false });
  };
  const sineRise = Math.asin(0.2) / (2 * Math.PI * 1000);
  if (input === "past edge") periodic(8e-3, 0, 4e-3);
  else if (input === "sine") periodic(1e-3, sineRise, 0.5e-3 - sineRise);
  else if (input === "triangle") periodic(1e-3, 0.3e-3, 0.7e-3);
  else if (input === "tone pin") d7.forEach((t, i) => out.push({ t, rising: i % 2 === 0 }));
  return out.filter((e) => e.t > from && e.t < to).sort((a, b) => a.t - b.t);
}

/**
 * The pin is low at the attach (about 71.12 ms): tied low, the square in its low half (68-72 ms), the triangle at
 * 1.2 V (0.12 ms into its period), the tone low (its next edge rises); the sine is at 4.2 V.
 */
const lowAtAttach = (input: string) => input === "idle low" || input === "past edge" || input === "triangle" || input === "tone pin";

function check(mode: Mode, input: string, s: Seen, what: string) {
  expect(s.attach, `${what}: attach marker`).toBeGreaterThan(AVR_START_UP_S);
  const all = edges(input, s.attach, T, s.d7);
  if (mode !== "LOW") {
    const want = all.filter((e) => (mode === "CHANGE" || e.rising === (mode === "RISING")) && e.t < T - RESPONSE);
    expect(s.d13.map((t) => +(t * 1e3).toFixed(4)), `${what}: interrupts (ms) for the edges at ${want.map((e) => (e.t * 1e3).toFixed(4)).join(" ")}`).toHaveLength(want.length);
    want.forEach((e, i) => {
      const d = s.d13[i]! - e.t;
      expect(d >= 0 && d < RESPONSE, `${what}: interrupt ${i} at ${s.d13[i]} for the edge at ${e.t}`).toBe(true);
    });
    return;
  }
  // LOW: the low windows after the attach. Interrupts fill each from its start (or the attach) to its end.
  const windows: [number, number][] = [];
  let start = lowAtAttach(input) ? s.attach : NaN;
  for (const e of all) {
    if (!e.rising) start = e.t;
    else if (!Number.isNaN(start)) windows.push([start, e.t]), (start = NaN);
  }
  if (!Number.isNaN(start)) windows.push([start, T]);
  if (windows.length === 0) return void expect(s.d13, `${what}: no low level, no interrupt`).toHaveLength(0);
  for (const t of s.d13) expect(windows.some(([a, b]) => t >= a && t < b + RESPONSE), `${what}: interrupt at ${t} outside a low window`).toBe(true);
  for (const [a, b] of windows) {
    const inside = s.d13.filter((t) => t >= a && t < b + RESPONSE);
    expect(inside.length, `${what}: interrupts in the low window ${a}-${b}`).toBeGreaterThan(0);
    expect(inside[0]! - a, `${what}: first interrupt in the window from ${a}`).toBeLessThan(RESPONSE);
    if (b < T - RESPONSE) expect(b - inside.at(-1)!, `${what}: last interrupt before the window's end at ${b}`).toBeLessThan(RESPONSE);
    for (let i = 1; i < inside.length; i++) expect(inside[i]! - inside[i - 1]!, `${what}: gap in the low window at ${inside[i]}`).toBeLessThan(10e-6);
  }
}

/** Core cases still wrong, with the reason (devolt ship-logs/intr/NOTES.md). */
function known(mode: Mode, input: string): string | undefined {
  if (input === "tone pin" && mode !== "LOW") return "the board's own output into its watched pin is seen one edge late";
  return undefined;
}

beforeAll(async () => {
  await initCore();
});

describe("attachInterrupt's first interrupt follows the ATmega328P datasheet on the core", () => {
  for (const pin of ["d2", "d3"] as const) {
    for (const mode of MODES) {
      for (const input of ["past edge", "idle high", "idle low", "sine", "triangle", "tone pin"]) {
        const reason = known(mode, input);
        (reason ? it.fails : it)(`${pin} ${mode}, ${input}${reason ? ` (not yet: ${reason})` : ""}`, () => {
          const c = circuit(mode, pin, input);
          for (const frame of [T, 1 / 60, 1e-3]) check(mode, input, core(c, T, frame), `${pin} ${mode} ${input}, frames of ${frame}`);
        });
      }
    }
  }
});
