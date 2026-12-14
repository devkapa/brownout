/**
 * W3R7 item 2: the core's readout of a resistor's `resistor_overload` stress
 * (`bo_engine_records` channel 4, `CoreEngine.getFailureStress()`) against
 * classic's `saveState().failureStress`, same key and units (the integral of
 * `P / P_max - 1`, recovering at 1/s, latching at 1). wave5-regulators'
 * four "first accepted step" recovery cases read it through the suite
 * adapter; this pins the readout itself, on the circuit those cases build
 * (a 7805 in current limit into a 0.25 W catalog resistor) and on a plain
 * rated resistor that latches.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const part = (id: string, kind: string, pins: string[], params: Record<string, number>, catalogUid?: string): Comp =>
  ({ id, kind, ...(catalogUid ? { catalogUid } : {}), pins: pins.map((p) => ({ id: p })), params }) as Comp;

const KEY = "resistor_overload\0rl\0";

/** wave5-regulators' `circuitWithLoad`: 9 V into a 7805 (iLimit 1 A) into `rl`. */
const regulatorInto = (resistance: number): SimCircuit =>
  ({
    components: [
      part("vs", "voltage_source", ["pos", "neg"], { voltage: 9 }),
      part("reg", "linear_reg", ["in", "gnd", "out"], { vout: 5, vdropout: 2, iLimit: 1 }),
      part("rl", "resistor", ["a", "b"], { resistance }, "resistor"),
    ],
    wires: [wire("vs", "pos", "reg", "in"), wire("vs", "neg", "reg", "gnd"), wire("reg", "out", "rl", "a"), wire("rl", "b", "vs", "neg")],
  }) as SimCircuit;

/** 5 V across a 50 ohm catalog resistor (0.25 W): 0.5 W, stress rate 1/s, latching at 1 s. */
const twiceRated: SimCircuit = {
  components: [part("vs", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("rl", "resistor", ["a", "b"], { resistance: 50 }, "resistor")],
  wires: [wire("vs", "pos", "rl", "a"), wire("vs", "neg", "rl", "b")],
} as SimCircuit;

/** Stress agreement: 1e-6 absolute (a microsecond of overload) + 1e-3 relative. */
const near = (core: number, classic: number, what: string): void => {
  expect(Math.abs(core - classic), `${what}: core ${core}, classic ${classic}`).toBeLessThanOrEqual(1e-6 + 1e-3 * Math.abs(classic));
};

describe("W3R7: a resistor's overload stress readout against classic", () => {
  beforeAll(async () => {
    await initCore();
  });

  it("reads a current-limited 7805's 2 ohm load's stress, and its recovery on easing to 100 ohm", () => {
    const classic = new SimEngine();
    const core = new CoreEngine();
    classic.load(regulatorInto(2));
    core.load(regulatorInto(2));
    for (let k = 0; k < 10; k++) {
      classic.step(1e-4);
      core.advance(core.simTime + 1e-4);
    }
    const before = classic.saveState().failureStress.get(KEY) ?? 0;
    expect(before, "classic accumulates in CC").toBeGreaterThan(1e-3);
    near(core.getFailureStress().get(KEY) ?? 0, before, "CC, 1 ms");
    expect(core.getFailureStress(), "a read commits nothing").toEqual(core.getFailureStress());

    classic.load(regulatorInto(100));
    core.load(regulatorInto(100));
    classic.step(1e-4);
    core.advance(core.simTime + 1e-4);
    const after = classic.saveState().failureStress.get(KEY) ?? 0;
    expect(after, "no growth on the first accepted step (wave5's claim)").toBeLessThanOrEqual(before + 1e-12);
    near(core.getFailureStress().get(KEY) ?? 0, after, "eased to 100 ohm, carried across the reload");
  });

  it("drops the entry when the resistor latches, as classic deletes it", () => {
    const classic = new SimEngine();
    const core = new CoreEngine();
    classic.load(twiceRated);
    core.load(twiceRated);
    classic.step(0.5);
    core.advance(core.simTime + 0.5);
    near(core.getFailureStress().get(KEY) ?? 0, classic.saveState().failureStress.get(KEY) ?? 0, "0.5 s at twice the rating");
    expect(core.getFailureStress().get(KEY)).toBeCloseTo(0.5, 6);
    for (let k = 0; k < 10; k++) {
      classic.step(0.1);
      core.advance(core.simTime + 0.1);
    }
    expect(Object.keys(core.getFailures())).toEqual(Object.keys(classic.getFailures()));
    expect(classic.saveState().failureStress.has(KEY)).toBe(false);
    expect(core.getFailureStress().has(KEY)).toBe(false);
  });
});
