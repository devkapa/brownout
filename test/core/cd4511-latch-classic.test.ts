/**
 * W4AVR-36: a CD4511 whose LE and BCD inputs a board drives, core vs classic. The sketch (bcd_4511.ino) writes a digit
 * with LE low, raises LE, then at once writes a different digit the display must not show. On hardware the LE rise
 * holds the digit present at that edge. Classic read LE once per solve, where it already stood high beside the second
 * digit (written a few us later, in the same 100 us step), and latched that one; it now replays the board's writes
 * (replayMcuWrites), as its clocked parts do. The core feeds the board's edges at their own times. Both show the digit
 * written before LE rose, on Uno and Nano, under the corpus board's wiring (test/fixtures/arduino-corpus).
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

const H = 1e-4;
const BOARD = JSON.parse(readFileSync(join(__dirname, "../fixtures/arduino-corpus/bcd_4511.sim.json"), "utf8")) as SimCircuit;
const SEGMENTS = ["a", "b", "c", "d", "e", "f", "g"];
/** Segment bits (a = bit 0) of digits 0-9. */
const DIGITS = [0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f];

function board(kind: "arduino_uno" | "arduino_nano"): SimCircuit {
  const circuit = structuredClone(BOARD);
  const u1 = circuit.components.find((c) => c.id === "U1")!;
  u1.kind = kind;
  (u1 as { catalogUid?: string }).catalogUid = kind === "arduino_uno" ? "ic-arduino-uno" : "ic-arduino-nano";
  u1.pins = u1.pins.filter((p) => kind === "arduino_nano" || !["a6", "a7"].includes(p.id));
  return circuit;
}

/** The lit segments (a = bit 0) at each time in `at` (seconds), from the segment nets' voltages. */
function shown(engine: { step?(h: number): void; advance?(t: number): void; getNetV(): Record<string, number> }, net: (pin: string) => string, at: number[]): number[] {
  const out: number[] = [];
  let k = 0;
  for (const sketchT of at) {
    // EDGEIC5: the board's first cycle runs AVR_START_UP_S after the load on both engines; `at` is the sketch's time.
    const t = AVR_START_UP_S + sketchT;
    while ((k + 1) * H <= t + 1e-12) {
      k++;
      if (engine.step) engine.step(H);
      else engine.advance!(k * H);
    }
    const v = engine.getNetV();
    out.push(SEGMENTS.reduce((bits, s, i) => bits | ((v[net(s)] ?? 0) > 2.5 ? 1 << i : 0), 0));
  }
  return out;
}

beforeAll(async () => {
  await initCore();
});

describe("a CD4511 latched by a board's LE, core vs classic (W4AVR-36)", () => {
  // Digit d is written at about 0.072 d s with LE low, LE rises 43 ms later and 9 - d is written at once; LE falls
  // 29 ms after that. Inside each latched window the display holds d.
  const at = [0.06, 0.13, 0.2, 0.275, 0.345];
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: the latch holds the digit written before LE rose, not the one written after`, () => {
      const circuit = board(kind);
      const core = new CoreEngine();
      core.load(circuit);
      const net = (s: string): string => core.getNetIdForPin("U3", `${s}_out`)!;
      const classic = new SimEngine();
      classic.load(circuit);
      const want = [0, 1, 2, 3, 4].map((d) => DIGITS[d]!);
      expect(shown(classic, net, at)).toEqual(want);
      expect(shown(core, net, at)).toEqual(want);
    });
  }
});
