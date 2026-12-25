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
 * The tone on D7 into D2/D3 through 1k is the board's own output into its own watched pin; its expected interrupts
 * add the tone vector's tail (TONE_TAIL). INTR3 fixed the core seeing it one edge late (devolt ship-logs/intr3/NOTES.md).
 * D12's edge just before the attach makes the core give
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
/** INTR2: intr_attach_late.ino, no output edge just before the attach (D8 open: D12 just after it; grounded: D12, then 100 us, a read of the pin and the attach). */
const HEX_LATE = readFileSync(join(__dirname, "../sim/engine/__fixtures__/intr_attach_late.hex"), "utf-8");
/**
 * Where the sketch stands D12 against the attach: "marker first" (intr_attach.ino), "attach first" (intr_attach_late.ino,
 * D12 two cycles after the EIMSK store), "marker, wait, attach" (intr_attach_late.ino with D8 grounded: D12, then
 * delayMicroseconds(100), digitalRead of the pin and the attach).
 */
const SHAPES = ["marker first", "attach first", "marker, wait, attach"] as const;
type Shape = (typeof SHAPES)[number];
const MODES = ["LOW", "CHANGE", "FALLING", "RISING"] as const;
type Mode = (typeof MODES)[number];

function circuit(mode: Mode, pin: "d2" | "d3", input: string, shape: Shape = "marker first"): SimCircuit {
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    { id: "U1", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((p) => ({ id: p.id })), params: { vcc: 5, hex: shape === "marker first" ? HEX : HEX_LATE, usb_power: 1 } } as Component,
    part("rg", "resistor", ["a", "b"], { resistance: 1000 }),
    // A 74HC04 shows D13 and D12 in the core's digital trace (g/1y, g/2y, inverted).
    part("g", "74hc04", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]),
  ];
  const wires = [w("U1", "gnd", "vcc", "neg"), w("rg", "b", "U1", pin), w("g", "vcc", "vcc", "pos"), w("g", "gnd", "vcc", "neg"), w("g", "1a", "U1", "d13"), w("g", "2a", "U1", "d12"), w("g", "3a", "U1", "d7")];
  const isc = MODES.indexOf(mode);
  if (!(isc & 1)) wires.push(w("U1", "d4", "vcc", "neg"));
  if (!(isc & 2)) wires.push(w("U1", "d5", "vcc", "neg"));
  if (pin === "d3") wires.push(w("U1", "d6", "vcc", "neg"));
  if (shape === "marker, wait, attach") wires.push(w("U1", "d8", "vcc", "neg"));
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

/**
 * Where an "attach first" sketch's interrupts are counted from: D12 rises two cycles after the EIMSK store, or after
 * the interrupt the store lets in (the ISR's toggle comes before D12's rise), so every interrupt the attach caused is
 * within this of D12's rise. No input of these cases crosses 3.0 V in it.
 */
const BEFORE_MARKER = 20e-6;
/**
 * A "marker, wait, attach" sketch's attach is this after D12's rise (delayMicroseconds(100), then about 6 us of
 * digitalRead and attachInterrupt, which no interrupt here lands in): its interrupts are counted from here.
 */
const WAIT = 100e-6;

/** The core over T in frames of `frame`: the attach (from D12's rise), and D13's and D7's edges after it. */
function core(c: SimCircuit, T: number, frame: number, shape: Shape = "marker first"): Seen {
  const e = new CoreEngine();
  e.load(c);
  e.enableTrace(true);
  e.clearTrace();
  for (let t = 0; t < T - 1e-12; ) e.advance((t = Math.min(T, t + frame)));
  const tr = e.readTrace();
  const marker = tr.find((x) => x.key === "g/2y" && x.value === 0)?.t ?? NaN;
  const attach = shape === "marker first" ? marker : shape === "attach first" ? marker - BEFORE_MARKER : marker + WAIT;
  return { attach, d13: tr.filter((x) => x.key === "g/1y" && x.t > attach).map((x) => x.t), d7: tr.filter((x) => x.key === "g/3y" && x.t > attach).map((x) => x.t) };
}

const T = AVR_START_UP_S + 0.025;
const RESPONSE = 6e-6;
/**
 * INTR3 (release blocker 34 bug 3): the tone's edge is the `st Z, r24` of tone()'s TIMER2_COMPA vector (arduino:avr
 * 1.8.7 Tone.cpp, toggle count -1), and with SREG-I clear in that vector the INT0/INT1 flag the edge sets waits for
 * its RETI. From the store to the RETI's end, by the 7810D Instruction Set Summary (section 31, p.280-284): st 2, four
 * lds 8, cp and three cpc 4, brge taken 2 (0 >= -1), 17 pop 34, out 1, reti 4 (as section 6.7.1, p.15): 55 cycles at
 * 16 MHz. Section 6.7 (p.15) then runs one more main-program instruction (the idle loop's sbiw/breq, 2 cycles) before
 * the response RESPONSE holds. Disassembly: devolt ship-logs/intr3/intr_attach.dis (__vector_7, 0x44e-0x4b4).
 */
const TONE_TAIL = 55 / 16e6;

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
    const want = all.filter((e) => (mode === "CHANGE" || e.rising === (mode === "RISING")) && e.t < T - RESPONSE - (input === "tone pin" ? TONE_TAIL : 0));
    expect(s.d13.map((t) => +(t * 1e3).toFixed(4)), `${what}: interrupts (ms) for the edges at ${want.map((e) => (e.t * 1e3).toFixed(4)).join(" ")}`).toHaveLength(want.length);
    const tail = input === "tone pin" ? TONE_TAIL : 0;
    want.forEach((e, i) => {
      const d = s.d13[i]! - e.t;
      expect(d >= tail && d < tail + RESPONSE, `${what}: interrupt ${i} at ${s.d13[i]} for the edge at ${e.t}`).toBe(true);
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

beforeAll(async () => {
  await initCore();
});

describe("attachInterrupt's first interrupt follows the ATmega328P datasheet on the core", () => {
  for (const pin of ["d2", "d3"] as const) {
    for (const mode of MODES) {
      for (const input of ["past edge", "idle high", "idle low", "sine", "triangle", "tone pin"]) {
        it(`${pin} ${mode}, ${input}`, () => {
          const c = circuit(mode, pin, input);
          for (const frame of [T, 1 / 60, 1e-3]) check(mode, input, core(c, T, frame), `${pin} ${mode} ${input}, frames of ${frame}`);
        });
      }
    }
  }
});

/**
 * INTR2 (release blocker 34): the same expectations with no output edge just before the attach. The pin's level when
 * the EIMSK store starts watching it is no edge (12.2.3, with ISC 00 until attachInterrupt writes EICRA), whatever
 * the board last read of it: the sine (4.2 V at the attach, its last crossing 0.09 ms before) and the tied-high pin
 * give no interrupt until their first selected crossing, and LOW none before the sine's first low half. With the pin
 * read 100 us after D12's edge and the attach right after ("marker, wait, attach"), the first crossing after the
 * attach is still the first interrupt, on the triangle (its first rise through 3.0 V 0.07 ms after the attach) as on
 * the sine. LOW with the pin low at the attach is left out: it interrupts at once, and with D12 after the attach
 * neither engine reached D12's store between interrupts when probed (devolt ship-logs/intr/probe-3.summary), where
 * the 7810D section 6.7 (p.15) runs one more instruction after each RETI; with D12 before it, the attach is known
 * from D12 only to within the read's few microseconds, which RESPONSE cannot hold.
 */
describe("attachInterrupt's first interrupt with no output edge before the attach (INTR2)", () => {
  for (const shape of ["attach first", "marker, wait, attach"] as const) {
    for (const pin of ["d2", "d3"] as const) {
      for (const mode of MODES) {
        for (const input of ["idle high", "sine", "triangle", "past edge"]) {
          if (mode === "LOW" && lowAtAttach(input)) continue;
          it(`${shape}: ${pin} ${mode}, ${input}`, () => {
            const c = circuit(mode, pin, input, shape);
            for (const frame of [T, 1 / 60, 1e-3]) check(mode, input, core(c, T, frame, shape), `${shape} ${pin} ${mode} ${input}, frames of ${frame}`);
          });
        }
      }
    }
  }
});
