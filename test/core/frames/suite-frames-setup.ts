/**
 * FRAME1: the core-suites cases as a frame-size corpus (vitest.core-frames.config.ts). Each case runs as its config
 * runs it; beside it this file records what the case gave the core adapter: the circuit of its first load, its AVR
 * start-up choice and integration method, and how far it stepped before anything a re-run could not repeat (a
 * reload after a step, an in-place edit, a serial write, a breakpoint, a state restore, ...). After the case, that
 * circuit is re-run for that span on the core alone (CORE_SUPPORTED_KINDS) at 1 ms frames, 20 ms frames and one
 * whole-run frame, and the runs are compared (frames.ts). The case's own verdict is not this file's business.
 *
 * One JSON line per recorded engine goes to `CORE_FRAMES_OUT` (scripts/core-frames-suites.ts reads them).
 */
import { appendFileSync } from "node:fs";
import { afterEach, beforeEach } from "vitest";
import { SimEngine } from "../suites/adapter.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { compareFrameRuns, runInFrames, type FrameFinding, type FrameRun } from "./frames.js";

interface Recorded {
  circuit: SimCircuit;
  json: string;
  avrRunning: boolean;
  method: "be" | "trap" | undefined;
  steps: number;
  /** Set when the case did something a re-run of the circuit alone cannot repeat: the span ends there. */
  stoppedAt: number | undefined;
  stoppedBy: string | undefined;
}

const OUT = process.env.CORE_FRAMES_OUT;
const SHARED_S = 0.02;
const FRAMES: readonly (number | null)[] = [1e-3, 20e-3, null];
let current: Recorded[] = [];
const records = new WeakMap<SimEngine, Recorded>();

type Internals = { _liveCircuit?: SimCircuit; _pendingIntegrationMethod?: "be" | "trap"; simTime: number; avrRunning: boolean };
const internals = (engine: SimEngine) => engine as unknown as Internals;
// Firmware strings are long and never edited in place; leaving them out keeps the per-step edit check cheap.
const shape = (circuit: SimCircuit) => JSON.stringify(circuit, (key, value: unknown) => (key === "hex" || key === "uf2" ? undefined : value));

function stop(engine: SimEngine, by: string): void {
  const rec = records.get(engine);
  if (rec && rec.stoppedAt === undefined) {
    rec.stoppedAt = internals(engine).simTime;
    rec.stoppedBy = by;
  }
}

const proto = SimEngine.prototype as unknown as Record<string, (...args: unknown[]) => unknown>;
for (const name of ["load", "coldLoad"] as const) {
  const original = proto[name]!;
  proto[name] = function (this: SimEngine, circuit: unknown) {
    const result = original.call(this, circuit);
    const rec = records.get(this);
    if (!rec || (rec.steps === 0 && name === "load")) {
      const fresh: Recorded = {
        circuit: structuredClone(circuit as SimCircuit),
        json: shape(circuit as SimCircuit),
        avrRunning: internals(this).avrRunning,
        method: rec?.method,
        steps: 0,
        stoppedAt: undefined,
        stoppedBy: undefined,
      };
      if (rec) current.splice(current.indexOf(rec), 1, fresh);
      else current.push(fresh);
      records.set(this, fresh);
    } else stop(this, name);
    return result;
  };
}
const originalStep = proto.step!;
proto.step = function (this: SimEngine, h: unknown) {
  const rec = records.get(this);
  if (rec && rec.stoppedAt === undefined) {
    const live = internals(this)._liveCircuit;
    if (live && shape(live) !== rec.json) stop(this, "in-place edit");
    else if (rec.steps === 0) rec.method = internals(this)._pendingIntegrationMethod;
    else if (internals(this)._pendingIntegrationMethod !== undefined && internals(this)._pendingIntegrationMethod !== rec.method) stop(this, "setIntegrationMethod");
  }
  const result = originalStep.call(this, h);
  if (rec) rec.steps++;
  return result;
};
for (const name of ["markDiscontinuity", "writeSerialInput", "setMcuBreakpoints", "stepMcu", "resumeMcu", "restoreState", "resetFailures", "dcOperatingPoint"]) {
  const original = proto[name];
  if (!original) continue;
  proto[name] = function (this: SimEngine, ...args: unknown[]) {
    stop(this, name);
    return original.apply(this, args);
  };
}

beforeEach(() => {
  current = [];
});

afterEach((context) => {
  const engines = current;
  current = [];
  for (const [index, rec] of engines.entries()) {
    const end = rec.stoppedAt ?? lastTime(rec);
    const line: Record<string, unknown> = { file: context.task.file?.name, test: context.task.name, engine: index, seconds: end, stoppedBy: rec.stoppedBy ?? null };
    if (!(end > 0)) {
      line.skipped = "no span";
    } else {
      const runs: FrameRun[] = FRAMES.map((frameS) =>
        runInFrames(rec.circuit, { seconds: end, frameS, sharedS: SHARED_S, engine: "core", avrRunning: rec.avrRunning, integrationMethod: rec.method }),
      );
      const [fine, ...others] = runs as [FrameRun, ...FrameRun[]];
      line.route = fine.state === "ran" ? "core" : fine.state;
      if (fine.state === "declined") line.reasons = fine.reasons;
      if (fine.state === "threw") line.error = fine.error;
      const findings: Record<string, FrameFinding[]> = {};
      for (const other of others) {
        const f = compareFrameRuns(fine, other);
        if (f.length > 0) findings[`${fine.label} vs ${other.label}`] = f;
      }
      line.findings = findings;
      line.edges = fine.state === "ran" ? [...fine.edges.values()].reduce((n, list) => n + list.length, 0) : 0;
      line.kinds = [...new Set(rec.circuit.components.map((c) => c.kind))].sort();
    }
    if (OUT) appendFileSync(OUT, `${JSON.stringify(line)}\n`);
  }
});

// The span a case stepped: the adapter's own clock when it was last read is not kept, so it is tracked here.
const lastTimes = new WeakMap<Recorded, number>();
function lastTime(rec: Recorded): number {
  return lastTimes.get(rec) ?? 0;
}
const stepWithTime = proto.step!;
proto.step = function (this: SimEngine, h: unknown) {
  const result = stepWithTime.call(this, h);
  const rec = records.get(this);
  if (rec) lastTimes.set(rec, internals(this).simTime);
  return result;
};
