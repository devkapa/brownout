/** A chip supplied from a ramp starts and stops driving where the ramp crosses its power window, with no driver committed. */
import { beforeAll, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const INPUTS = ["1a", "2a", "3a", "4a", "5a", "6a"];

beforeAll(async () => {
  await initCore();
});

it("a capacitor it charges reads the same whatever frames the engine is advanced in", () => {
  // 0 to 6 V at 211 Hz: the 74HC14 leaves its 1.8 V floor and falls back under it every period. One long step used to run on
  // with the output as it stood when the step was planned, 0.38 V off at 20 ms.
  const c: SimCircuit = {
    components: [part("g", "signal_gen", ["pos", "neg"], { waveform: "triangle", frequency: 211, offset: 3, amplitude: 3, phaseDeg: 0, rSource: 0 }), part("v", "voltage_source", ["pos", "neg"], { voltage: 5 }),
      part("u", "74hc14", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]), part("r", "resistor", ["a", "b"], { resistance: 10_000 }), part("c", "capacitor", ["a", "b"], { capacitance: 100e-9 }), part("rl", "resistor", ["a", "b"], { resistance: 47_000 })],
    wires: [w("g", "neg", "v", "neg"), w("u", "vcc", "g", "pos"), w("u", "gnd", "v", "neg"), ...INPUTS.map((p) => w("u", p, "v", "neg")),
      w("u", "1y", "r", "a"), w("r", "b", "c", "a"), w("c", "b", "v", "neg"), w("rl", "a", "c", "a"), w("rl", "b", "v", "neg")],
  };
  const reads = [1e-2, 1e-3, 1e-5].map((frame) => {
    const e = new CoreEngine();
    e.load(c);
    for (let k = 1; k <= Math.round(0.02 / frame); k++) e.advance(k * frame);
    return e.getNetV()[e.getNetIdForPin("c", "a")!]!;
  });
  expect(reads[2]!).toBeGreaterThan(1.9);
  for (const v of reads) expect(Math.abs(v - reads[2]!)).toBeLessThan(1e-4);
});
