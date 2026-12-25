/**
 * CFGATE1: runs a closed-form case (cases.ts) on one engine in frames of a given size, as a host does (each
 * `run()` one frame, a switch flipped between frames), and reads it where the closed form is known.
 *
 * - probeRun: the reading at one probe's time, the run's last (partial) frame ending there, as capf3 read it.
 * - tailRun: one run to the tail's end with every accepted step's readout (onSample), for the classic comparison.
 */
import type { CoreEngine } from "../../../src/core/engine.js";
import { HeadlessRunner, type HeadlessSample } from "../../../src/host/headless.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { w0I, w0V, type ClosedFormCase, type Probe } from "./cases.js";

export type EngineName = "auto" | "classic";

export interface RunResult {
  readonly route: string;
  readonly endT: number;
  readonly netV: Record<string, number>;
  readonly elementI: Record<string, number>;
  /** Core trace edges (core only). */
  readonly edges: readonly { t: number; key: string; value: number }[];
  readonly samples: readonly HeadlessSample[];
  /** Net id of each `component.pin`. */
  readonly nets: Record<string, string>;
}

export const frameLabel = (frameS: number | null): string => (frameS === null ? "whole" : frameS === 1 / 60 ? "1/60 s" : `${frameS * 1e3} ms`);

/** The frame ends a host with frames of `frameS` passes on the way to `end`, plus the flip's instant. */
function frameEnds(frameS: number | null, end: number, flipT: number | undefined): number[] {
  const ends = new Set<number>([end]);
  if (flipT !== undefined && flipT > 0 && flipT < end) ends.add(flipT);
  if (frameS !== null) for (let k = 1; k * frameS < end * (1 - 1e-12); k++) ends.add(k * frameS);
  const sorted = [...ends].sort((a, b) => a - b);
  // A flip 1e-12 off a frame end is that frame end (k / 60 is not 0.05 to the last bit).
  return sorted.filter((t, i) => i === 0 || t - sorted[i - 1]! > 1e-12 * end);
}

export function runCase(c: ClosedFormCase, engine: EngineName, frameS: number | null, end: number, keepSamples = false): RunResult {
  const runner = new HeadlessRunner({ engine });
  let circuit: SimCircuit = structuredClone(c.circuit);
  runner.load(circuit);
  const core = runner.activeEngine === "core" ? (runner.readout as unknown as CoreEngine) : null;
  core?.enableTrace(true);
  const edges: { t: number; key: string; value: number }[] = [];
  const samples: HeadlessSample[] = [];
  const flip = () => {
    if (!c.flip) return;
    if (core) core.setParams([{ componentId: c.flip.component, params: { closed: c.flip.closed } }]);
    else {
      // Classic has no live switch: a reload with the switch's new param keeps state (SimEngine.load carries caps and
      // inductors across a load whose ids are unchanged; the runner keeps the clock).
      circuit = structuredClone(circuit);
      circuit.components.find((p) => p.id === c.flip!.component)!.params.closed = c.flip.closed;
      runner.load(circuit);
    }
  };
  if (c.flip?.t === 0) flip();
  for (const t of frameEnds(frameS, end, c.flip?.t)) {
    runner.run({ durationS: t - runner.simTime, maxSteps: 10_000_000, ...(keepSamples ? { onSample: (s: HeadlessSample) => void samples.push(s) } : {}) });
    if (core) {
      edges.push(...core.readTrace());
      core.clearTrace();
    }
    if (c.flip && c.flip.t > 0 && Math.abs(t - c.flip.t) <= 1e-12 * end) flip();
  }
  const s = runner.snapshot();
  const route = runner.activeEngine === "core" ? "core" : `classic${runner.engineFallbackReasons.length ? ` (${runner.engineFallbackReasons.join(", ")})` : ""}`;
  // A reading keyed by component pin, so the closed form names nets the way cases.ts does.
  const netV: Record<string, number> = {};
  const nets: Record<string, string> = {};
  for (const comp of c.circuit.components) for (const p of comp.pins) {
    const net = runner.netIdFor(comp.id, p.id);
    if (net !== undefined) {
      netV[`${comp.id}.${p.id}`] = s.netV[net]!;
      nets[`${comp.id}.${p.id}`] = net;
    }
  }
  return { route, endT: s.simTime, netV, elementI: s.elementI, edges, samples, nets };
}

export interface CfFinding {
  readonly key: string;
  readonly detail: string;
}

/** How far a reading is off its closed form, in W0 (> 1 fails). */
export const overW0 = (what: "v" | "i", got: number, ref: number): number => Math.abs(got - ref) / (what === "v" ? w0V(ref) : w0I(ref));

/** The probe's readings against the closed form at one frame size: a finding per reading past W0. */
export function judgeProbe(c: ClosedFormCase, probe: Probe, frameS: number | null): { findings: CfFinding[]; route: string } {
  const r = runCase(c, "auto", frameS, probe.t);
  const where = `${c.id} @ ${frameLabel(frameS)}`;
  if (r.route !== "core") return { findings: [{ key: `${where} :: route`, detail: r.route }], route: r.route };
  const findings: CfFinding[] = [];
  for (const { at, ref } of probe.v) {
    const got = r.netV[`${at[0]}.${at[1]}`]!;
    const w = overW0("v", got, ref);
    if (!(w <= 1)) findings.push({ key: `${where} :: v(${at.join(".")}) ${probe.label}`, detail: `got ${got.toExponential(6)} V, closed form ${ref.toExponential(6)} V (${w.toFixed(2)} W0)` });
  }
  for (const { el, ref } of probe.i) {
    const got = r.elementI[el]!;
    const w = overW0("i", got, ref);
    if (!(w <= 1)) findings.push({ key: `${where} :: i(${el}) ${probe.label}`, detail: `got ${got.toExponential(6)} A, closed form ${ref.toExponential(6)} A (${w.toFixed(2)} W0)` });
  }
  return { findings, route: r.route };
}

/** The crossing's time from the core trace (the first edge of the slot to the expected level) against the closed form. */
export function judgeCrossing(c: ClosedFormCase, frameS: number | null): CfFinding[] {
  const x = c.crossing!;
  const r = runCase(c, "auto", frameS, c.tail[1]);
  const key = `${c.id} @ ${frameLabel(frameS)} :: crossing ${x.slot}`;
  if (r.route !== "core") return [{ key: `${c.id} @ ${frameLabel(frameS)} :: route`, detail: r.route }];
  const edge = r.edges.find((e) => e.key === x.slot && e.value === x.to && e.t > (c.flip?.t ?? 0));
  if (!edge) return [{ key, detail: "no edge" }];
  const dt = edge.t - x.t;
  return Math.abs(dt) <= x.tol ? [] : [{ key, detail: `at ${edge.t.toExponential(9)} s, closed form ${x.t.toExponential(9)} s (${dt.toExponential(3)} s, tolerance ${x.tol.toExponential(2)} s)` }];
}
