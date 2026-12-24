/**
 * R174's judging (fine-reference.ts) on hand-built samples: the reference's numbers here come from no engine.
 */
import { describe, expect, it } from "vitest";
import "../../../src/sim/engine/sim-engine.js";
import { judgeFineReference, R174_DIVERGENCE_ID, type FineReferenceSpec } from "./fine-reference.js";
import { SKELETONS, buildSkeletonCircuit } from "./skeleton-fixtures.js";
import type { StimulusStepSample } from "./stimuli.js";
import type { Mismatch } from "./types.js";

const sample = (simTime: number, v: number, i: number): StimulusStepSample => ({ phaseIndex: 0, simTime, netV: { n1: v }, elementI: { d1: i }, digitalState: {} });
const spec: FineReferenceSpec = {
  ruling: "R174",
  reason: "hand-built reference.",
  evaluate: () => ({ netV: new Map([["n1", [1.0, 2.0]]]), elementI: new Map([["d1", [0.01, 0.02]]]) }),
};
const mismatch = (category: "netV" | "elementI" | "digitalState", id: string, sampleTime: number, classicValue: number, coreValue: number): Mismatch => ({ category, id, sampleTime, phaseIndex: 0, classicValue, coreValue, detail: "" });

describe("R174 fine-reference judging", () => {
  it("explains a covered mismatch where the core holds W0 of the reference, and records classic's distance", () => {
    // n1 at t=1: reference 1.0 V, W0 1.1 mV; core 1.0005 V (0.45 W0), classic 1.2 V (182 W0).
    const { explained, remaining, coreOff } = judgeFineReference(spec, {} as never, [sample(1, 1.0005, 0.01), sample(2, 2.0, 0.02)], [mismatch("netV", "n1", 1, 1.2, 1.0005)]);
    expect(remaining).toEqual([]);
    expect(coreOff).toEqual([]);
    expect(explained).toHaveLength(1);
    expect(explained[0]!.divergenceId).toBe(R174_DIVERGENCE_ID);
    expect(explained[0]!.richardson!.classicError / explained[0]!.richardson!.tolerance).toBeCloseTo(0.2 / 1.1e-3, 6);
  });

  it("fails a core sample off the reference whether or not classic agrees, and leaves uncovered and digital mismatches alone", () => {
    // d1 at t=2: reference 20 mA, W0 20.001 uA; the core is 30 uA off (1.5 W0) and classic agrees with the core.
    const digital = mismatch("digitalState", "u1/q", 2, 0, 1);
    const uncovered = mismatch("netV", "n9", 2, 0, 1);
    const offCore = mismatch("elementI", "d1", 2, 0.019, 0.02003);
    const { explained, remaining, coreOff } = judgeFineReference(spec, {} as never, [sample(1, 1.0, 0.01), sample(2, 2.0, 0.02003)], [digital, uncovered, offCore]);
    expect(explained).toEqual([]);
    expect(remaining).toEqual([digital, uncovered, offCore]);
    expect(coreOff.map((m) => [m.category, m.id, m.sampleTime])).toEqual([["sidecar", "R174 elementI d1", 2]]);
  });

  it("explains only inside the reference's windows when it sets them, and still holds every core sample to it", () => {
    // n1 is covered at both instants and classic is off the reference at both; only t=1 lies inside [0.5, 1].
    const windowed: FineReferenceSpec = { ...spec, evaluate: (c, s) => ({ ...spec.evaluate(c, s), windows: [{ fromS: 0.5, untilS: 1 }] }) };
    const inside = mismatch("netV", "n1", 1, 1.2, 1.0005);
    const outside = mismatch("netV", "n1", 2, 2.2, 2.0);
    const { explained, remaining, coreOff } = judgeFineReference(windowed, {} as never, [sample(1, 1.0005, 0.01), sample(2, 2.0, 0.02)], [inside, outside]);
    expect(explained.map((h) => h.mismatch)).toEqual([inside]);
    expect(remaining).toEqual([outside]);
    expect(coreOff).toEqual([]);
  });
});

describe("the triac skeleton's fine reference (R174, Q-W3-28)", () => {
  const spec = SKELETONS.find((s) => s.kind === "triac")!;
  const circuit = buildSkeletonCircuit(spec);
  // Phases: 0 to 0.02 s gate 0 V, to 0.06 s gate 5 V, to 0.1 s gate 0 V; the source -10 V to +10 V, 0.1 ms edges.
  const phaseOf = (t: number) => (t <= 0.02 ? 0 : t <= 0.06 ? 1 : 2);
  const at = (ts: readonly number[]) => ts.map((simTime) => ({ simTime, phaseIndex: phaseOf(simTime) }));

  it("commutes at the closed-form instants: fired by the gate at 0.02 s, then off at |vs| = vtm and refired at |vs| = vtm on each edge, and off at ih once the gate is gone", () => {
    const ref = spec.fineReference!.evaluate(circuit, at([0.0199, 0.0201, 0.035, 0.0999]));
    // On an edge (20 V in 0.1 ms) vs crosses -vtm at 8.8 V into it and +vtm at 11.2 V; the gate-less drop-out at 0.06 s
    // is where the reverse current falls under ih: vs = -(vtm + ih (R + ron)) = -1.7005 V, 8.2995 V into the edge.
    const edge = (t0: number, dv: number) => t0 + (dv / 20) * 1e-4;
    const want = [0.02, edge(0.02, 8.8), edge(0.02, 11.2), edge(0.0301, 8.8), edge(0.0301, 11.2), edge(0.04, 8.8), edge(0.04, 11.2), edge(0.0501, 8.8), edge(0.0501, 11.2), edge(0.06, 8.2995)];
    const from = (ref.windows ?? []).map((w) => w.fromS);
    expect(from.length).toBe(want.length);
    from.forEach((t, k) => expect(Math.abs(t - want[k]!), `commutation ${k}`).toBeLessThan(1e-8));
  });

  it("holds the closed forms: blocking n1 = vs / (1 + R gOff), conducting n1 = (vs / R - pol vtm / ron) / (1 / R + 1 / ron)", () => {
    const ref = spec.fineReference!.evaluate(circuit, at([0.0199, 0.0201, 0.035, 0.0999]));
    const n1 = [...ref.netV.values()][0]!;
    expect(n1[0]).toBeCloseTo(-10 / (1 + 100e-9), 12);
    expect(n1[1]).toBeCloseTo((10 / 100 + 12) / 10.01, 12);
    expect(n1[2]).toBeCloseTo((-10 / 100 - 12) / 10.01, 12);
    expect(n1[3]).toBeCloseTo(-10 / (1 + 100e-9), 12);
  });
});

