/** POLL1: the circuits and runner of poll-read.test.ts (devolt ship-logs/poll; the closed forms are there). */
import { readFileSync } from "node:fs";

import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { coreCall } from "../../src/core/wasm.js";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const HEX = readFileSync(new URL("../sim/engine/__fixtures__/poll_reads.hex", import.meta.url), "utf-8");

export type Mode = 0 | 1 | 2 | 3 | 4;
export type Input = "sine" | "square" | "slow sine" | "high";

/** `d2Tie`: D2 (held low) also reaches D8 through 100k, as in the release-blocker circuit (D8 is then 100/101 of the input). */

export function pollCircuit(mode: Mode, input: Input, d2Tie = false): SimCircuit {
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    { id: "U1", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((p) => ({ id: p.id })), params: { vcc: 5, hex: HEX, usb_power: 1 } } as Component,
    part("rg", "resistor", ["a", "b"], { resistance: 1000 }),
    // A 74HC04 puts D12 (the start marker) in the core's trace (g/1y, inverted).
    part("g", "74hc04", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]),
  ];
  const wires = [w("U1", "gnd", "vcc", "neg"), w("g", "vcc", "vcc", "pos"), w("g", "gnd", "vcc", "neg"), w("g", "1a", "U1", "d12"), w("rg", "b", "U1", mode === 4 ? "a0" : "d8")];
  ["d4", "d5", "d6"].forEach((p, i) => {
    if (mode & (1 << i)) wires.push(w("U1", p, "vcc", "neg"));
  });
  if (d2Tie) {
    comps.push(part("r", "resistor", ["a", "b"], { resistance: 100_000 }));
    wires.push(w("U1", "d2", "r", "a"), w("r", "b", "U1", "d8"));
  }
  if (input === "high") wires.push(w("rg", "a", "vcc", "pos"));
  else {
    const g = input === "square" ? { waveform: "square", frequency: 1000 } : { waveform: "sine", frequency: input === "slow sine" ? 50 : 1000 };
    comps.push(part("gen", "signal_gen", ["pos", "neg"], { amplitude: 2.5, offset: 2.5, rSource: 0, ...g }));
    wires.push(w("gen", "neg", "vcc", "neg"), w("gen", "pos", "rg", "a"));
  }
  return { components: comps, wires };
}

export const POLL_T = AVR_START_UP_S + 0.06;
export const FRAMES: [string, number][] = [["1 ms", 1e-3], ["1/60 s", 1 / 60], ["whole run", POLL_T]];

/**
 * Runs the board over POLL_T in frames of `frame`: its serial report, D12's rise, the engine's stat counters and
 * (AVCC1) the board's AVCC, its 5 V above its GND, as the lowest and highest any frame showed.
 */
export function runPoll(c: SimCircuit, frame: number, T = POLL_T): { serial: string; marker: number; stats: number[]; avcc: [number, number] } {
  const e = new CoreEngine();
  e.load(c);
  e.enableTrace(true);
  e.clearTrace();
  let serial = "";
  let avcc: [number, number] = [Infinity, -Infinity];
  for (let t = 0; t < T - 1e-12; ) {
    e.advance((t = Math.min(T, t + frame)));
    serial += e.drainSerialOutput().U1 ?? "";
    const v = e.getNetV();
    const rail = v[e.getNetIdForPin("U1", "5v")!]! - v[e.getNetIdForPin("U1", "gnd")!]!;
    avcc = [Math.min(avcc[0], rail), Math.max(avcc[1], rail)];
  }
  const marker = e.readTrace().find((x) => x.key === "g/1y" && x.value === 0)?.t ?? NaN;
  const h = (e as unknown as { _handle: number })._handle;
  const stats = coreCall((x) => [4, 8, 10, 12].map((i) => x.bo_engine_stat(h, i)));
  return { serial, marker, stats, avcc };
}
