/**
 * The PHYSICAL step of a board's drive edge, from the sketch's own instruction timing, for the classic-vs-core chip
 * tests (hd44780, ic-state, max7219, servo).
 *
 * A board runs sketch cycle 0 at AVR_START_UP_CYCLES (1,056,398 at 16 MHz) after the load, and a step of `h` seconds
 * is h x 16 MHz cycles (1600 at 100 us). An instruction at sketch cycle c therefore falls in the absolute step
 * ceil((1,056,398 + c) / 1600), and the tests count steps after a lead of ceil(1,056,398 / 1600) = 661 of them:
 * step(c) = ceil((1,056,398 + c) / 1600) - 661. For a compiled sketch c is read off avr8js running the hex alone,
 * with its three timers and no circuit (none of these sketches reads a pin), on the manual's cycle counts
 * (avr-manual-time.ts: CBI 2, interrupt entry 4, the SEI/RETI hold; AVRCYC3).
 *
 * The core must show each change on that step exactly. Classic's steps are written out beside each edge in the tests:
 * what classic 0.10.0 does, a recorded limit (it places a drive made outside the 16 steps after a pin turns output at
 * the next step, one step late; exact placement costs it 20 to 40 % more CPU).
 */
import { AVRIOPort, AVRTimer, CPU, avrInstruction, portBConfig, portDConfig, timer0Config, timer1Config, timer2Config } from "avr8js";
import { RetimedCPU, retimedStep } from "./avr-manual-time.js";
import { expect } from "vitest";
import { AVR_START_UP_CYCLES } from "../../src/sim/engine/arduino.js";

const CLOCK_HZ = 16_000_000;

/** The step, after the lead, whose end first holds what the instruction at sketch cycle `cycle` did. */
export function physicalStep(cycle: number, h = 100e-6): number {
  const perStep = Math.round(h * CLOCK_HZ);
  const at = AVR_START_UP_CYCLES + cycle;
  // A write on the boundary itself would not have one answer: none of these sketches has one within a cycle of it.
  if (at % perStep < 2 || at % perStep > perStep - 2) throw new Error(`cycle ${cycle} is on a step boundary`);
  return Math.ceil(at / perStep) - Math.ceil(AVR_START_UP_CYCLES / perStep);
}

/**
 * The sketch cycles at which each of port B's and D's output pins rose and fell, over `seconds`: on the manual's
 * cycle counts (the core's, the default), or on avr8js's own (`"classic"`, where a test's classic column is the
 * sketch's timing on classic).
 */
export function traceDrives(hex: string, seconds: number, timing: "manual" | "classic" = "manual"): (pin: string, edge: "rise" | "fall", n: number) => number {
  const flash = new Uint8Array(0x8000);
  for (const line of hex.split("\n")) {
    if (line[0] !== ":" || line.slice(7, 9) !== "00") continue;
    const at = parseInt(line.slice(3, 7), 16);
    for (let i = 0; i < parseInt(line.slice(1, 3), 16); i++) flash[at + i] = parseInt(line.slice(9 + 2 * i, 11 + 2 * i), 16);
  }
  const cpu = timing === "manual" ? new RetimedCPU(new Uint16Array(flash.buffer)) : new CPU(new Uint16Array(flash.buffer));
  for (const config of [timer0Config, timer1Config, timer2Config]) new AVRTimer(cpu, config);
  const cycles = new Map<string, number[]>();
  for (const [name, config] of [["B", portBConfig], ["D", portDConfig]] as const) {
    let last = 0;
    new AVRIOPort(cpu, config).addListener((port) => {
      const now = port & cpu.data[config.DDR]!;
      for (let bit = 0; bit < 8; bit++) {
        if (!(((now ^ last) >> bit) & 1)) continue;
        const key = `${name}${bit} ${(now >> bit) & 1 ? "rise" : "fall"}`;
        if (!cycles.has(key)) cycles.set(key, []);
        cycles.get(key)!.push(cpu.cycles);
      }
      last = now;
    });
  }
  while (cpu.cycles < seconds * CLOCK_HZ) {
    if (timing === "manual") retimedStep(cpu);
    else {
      avrInstruction(cpu);
      cpu.tick();
    }
  }
  return (pin, edge, n) => {
    const cycle = cycles.get(`${pin} ${edge}`)?.[n];
    if (cycle === undefined) throw new Error(`${pin} has no ${edge} ${n}`);
    return cycle;
  };
}

/** The `[step, value]` of each change in `values`, whose entry i is the record after step i + 1 (step 0: `initial`). */
export function changes(initial: string, values: string[]): Array<[number, string]> {
  return values.flatMap((v, i): Array<[number, string]> => (v === (i ? values[i - 1] : initial) ? [] : [[i + 1, v]]));
}

/** A change of the record: the physical step (the core's), classic 0.10.0's recorded step, and the value from then on. */
export type Edge = [core: number, classic: number, value: unknown];

/**
 * One engine's records (entry i: after step i + 1, as JSON) change on exactly the steps in `slot` of `edges` (0: the
 * core's, 1: classic's) to exactly their values: state, order and count, at every step. The first row is the record
 * after step 1. Numbers compare to 1e-9.
 */
export function expectChanges(records: string[], edges: Edge[], slot: 0 | 1, message: string): void {
  const round = (_: string, v: unknown): unknown => (typeof v === "number" ? Number(v.toFixed(9)) : v);
  const seen = changes("", records.map((v) => JSON.stringify(JSON.parse(v), round))).map(([n, v]) => [n, JSON.parse(v)]);
  expect(seen, message).toEqual(edges.map((e) => [e[slot], JSON.parse(JSON.stringify(e[2], round))]));
}

/** Both engines' records against `edges`. */
export function expectEdges(classic: string[], core: string[], edges: Edge[]): void {
  expectChanges(core, edges, 0, "core: the physical steps");
  expectChanges(classic, edges, 1, "classic: its recorded steps");
}
