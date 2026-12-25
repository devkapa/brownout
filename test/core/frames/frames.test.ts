/** FRAME1: the frame-size comparison itself (frames.ts), which scripts/core-frames-gate.ts trusts. */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../../src/core/wasm.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { compareFrameRuns, runInFrames, type FrameRun } from "./frames.js";

const run = (edges: Record<string, [number, number][]>, netV: Record<string, number> = {}): FrameRun => ({
  state: "ran",
  label: "x",
  readings: [{ t: 0.02, netV, elementI: {}, digitalState: { d: Number.NaN }, failures: [] }],
  edges: new Map(Object.entries(edges).map(([k, list]) => [k, list.map(([t, value]) => ({ t, value }))])),
});

beforeAll(async () => {
  await initCore();
});

describe("compareFrameRuns", () => {
  it("passes edges within 5 us and NaN against NaN; flags a 6 us edge, a lost edge and a value past W0", () => {
    expect(compareFrameRuns(run({ q: [[1e-3, 1]] }, { n: 1 }), run({ q: [[1e-3 + 4e-6, 1]] }, { n: 1.0009 }))).toEqual([]);
    expect(compareFrameRuns(run({ q: [[1e-3, 1]] }), run({ q: [[1e-3 + 6e-6, 1]] })).map((f) => f.kind)).toEqual(["edge-time"]);
    expect(compareFrameRuns(run({ q: [[1e-3, 1]] }), run({ q: [] })).map((f) => f.kind)).toEqual(["edge-count"]);
    expect(compareFrameRuns(run({}, { n: 1 }), run({}, { n: 1.0012 })).map((f) => f.kind)).toEqual(["value"]);
  });

  it("a 1 kHz sine into a 74LS161 counts the same at 1 ms, 20 ms and whole-run frames (SINECHIP1)", () => {
    const circuit = JSON.parse(readFileSync(join(__dirname, "../../fixtures/frames/sine-1k-74ls161-clk.sim.json"), "utf8")) as SimCircuit;
    const runs = [1e-3, 20e-3, null].map((frameS) => runInFrames(circuit, { seconds: 0.06, frameS, sharedS: 0.02 }));
    expect(runs.map((r) => r.state)).toEqual(["ran", "ran", "ran"]);
    const fine = runs[0]!;
    expect(fine.state === "ran" && (fine.edges.get("u/qa")?.length ?? 0)).toBeGreaterThan(20);
    for (const other of runs.slice(1)) expect(compareFrameRuns(fine, other)).toEqual([]);
  });
});
