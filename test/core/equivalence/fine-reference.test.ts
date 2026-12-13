/**
 * R174's judging (fine-reference.ts) on hand-built samples: the reference's numbers here come from no engine.
 */
import { describe, expect, it } from "vitest";
import { judgeFineReference, R174_DIVERGENCE_ID, type FineReferenceSpec } from "./fine-reference.js";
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
});
