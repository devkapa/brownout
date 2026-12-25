/**
 * FRAME1 (release blocker 27): the core's answer must not depend on the frame size, the `durationS` a host passes
 * each `run()` (the app passes one animation frame's worth). No reference engine: the same circuit runs on the core
 * at several frame sizes and the runs are compared with each other, at the times they share (every `sharedS`, and
 * the end), on every net voltage, element current and digital slot, and on the digital trace's edges (count and
 * time per slot).
 *
 * Tolerance: values W0 (100 uV + 1e-3|v|; 1 nA + 1e-3|i|), digital slots exact, edges within `edgeTolS`
 * (default 5 us; an MCU board's 100 us core step where the caller says so).
 */
import type { CoreEngine } from "../../../src/core/engine.js";
import { CORE_SUPPORTED_KINDS } from "../../../src/core/kinds.js";
import { HeadlessRunner } from "../../../src/host/headless.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";

export interface FrameReading {
  readonly t: number;
  readonly netV: Record<string, number>;
  readonly elementI: Record<string, number>;
  readonly digitalState: Record<string, number>;
  readonly failures: readonly string[];
}

export interface FrameEdge {
  readonly t: number;
  readonly value: number;
}

export type FrameRun =
  | {
      readonly state: "ran";
      readonly label: string;
      /** Readings at each shared time (index k: t = (k + 1) * sharedS) and, last, at the end. */
      readonly readings: readonly FrameReading[];
      readonly edges: ReadonlyMap<string, readonly FrameEdge[]>;
    }
  | { readonly state: "declined"; readonly label: string; readonly at: "load" | "mid-run"; readonly reasons: readonly string[] }
  | { readonly state: "threw"; readonly label: string; readonly error: string };

export interface FrameRunOptions {
  /** Simulated seconds in all. */
  readonly seconds: number;
  /** The frame (`durationS` per `run()`); `null`: one run of `seconds`. */
  readonly frameS: number | null;
  /** Readings are kept at every multiple of this (a multiple of `frameS`) and at the end. */
  readonly sharedS: number;
  /** `"auto"` (the corpus) or `"core"` with CORE_SUPPORTED_KINDS (a suite case's AVR start-up seed needs `"core"`). */
  readonly engine?: "auto" | "core";
  readonly avrRunning?: boolean;
  readonly integrationMethod?: "be" | "trap";
  readonly maxSteps?: number;
}

function message(error: unknown): string {
  return (error instanceof Error ? error.message : String(error)).split("\n")[0]!.slice(0, 200);
}

function frameLabel(frameS: number | null): string {
  return frameS === null ? "whole" : `${frameS * 1e3} ms`;
}

/** One run of `circuit` on the core in frames of `frameS`. */
export function runInFrames(circuit: SimCircuit, options: FrameRunOptions): FrameRun {
  const label = frameLabel(options.frameS);
  const engine = options.engine ?? "auto";
  const runner = new HeadlessRunner(
    engine === "core"
      ? { engine: "core", coreSupportedKinds: CORE_SUPPORTED_KINDS, avrRunning: options.avrRunning ?? false }
      : { engine: "auto" },
  );
  try {
    runner.load(structuredClone(circuit));
  } catch (error) {
    return { state: "threw", label, error: `load: ${message(error)}` };
  }
  if (runner.activeEngine !== "core") return { state: "declined", label, at: "load", reasons: [...runner.engineFallbackReasons] };
  const core = runner.readout as unknown as CoreEngine;
  core.enableTrace(true);
  const edges = new Map<string, FrameEdge[]>();
  const drain = () => {
    for (const e of core.readTrace()) {
      const list = edges.get(e.key) ?? [];
      list.push({ t: e.t, value: e.value });
      edges.set(e.key, list);
    }
    core.clearTrace();
  };
  const readings: FrameReading[] = [];
  const read = (t: number) => {
    const s = runner.snapshot();
    if (s.simTime !== t) throw new Error(`frame end ${s.simTime} is not ${t}`);
    readings.push({ t, netV: s.netV, elementI: s.elementI, digitalState: s.digitalState, failures: Object.keys(s.failures).sort() });
  };
  const frame = options.frameS ?? options.seconds;
  // A last partial frame ends the run at `seconds` when it is not a whole number of frames.
  const frames = Math.max(1, Math.ceil(options.seconds / frame - 1e-9));
  const endOf = (k: number) => (k === frames ? options.seconds : k * frame);
  const perShared = options.frameS === null ? Number.POSITIVE_INFINITY : Math.round(options.sharedS / frame);
  try {
    for (let k = 1; k <= frames; k++) {
      // To k * frame exactly, not by summing frames: the shared instants must be the same double in every run.
      runner.run({
        durationS: endOf(k) - runner.simTime,
        maxSteps: options.maxSteps ?? 1_000_000,
        ...(k === 1 && options.integrationMethod ? { integrationMethod: options.integrationMethod } : {}),
      });
      if (runner.activeEngine !== "core") return { state: "declined", label, at: "mid-run", reasons: [...runner.engineFallbackReasons] };
      drain();
      if (k % perShared === 0 && k < frames) read(k * frame);
    }
    read(options.seconds);
  } catch (error) {
    return { state: "threw", label, error: `run: ${message(error)}` };
  }
  return { state: "ran", label, readings, edges };
}

export type FrameFinding =
  | { readonly kind: "value"; readonly what: "netV" | "elementI"; readonly key: string; readonly t: number; readonly a: number; readonly b: number; readonly overW0: number }
  | { readonly kind: "digital"; readonly key: string; readonly t: number; readonly a: number | undefined; readonly b: number | undefined }
  | { readonly kind: "failures"; readonly t: number; readonly a: readonly string[]; readonly b: readonly string[] }
  | { readonly kind: "edge-count"; readonly key: string; readonly a: number; readonly b: number; readonly firstAt: number }
  | { readonly kind: "edge-time"; readonly key: string; readonly index: number; readonly ta: number; readonly tb: number; readonly dt: number }
  | { readonly kind: "route"; readonly a: string; readonly b: string };

const w0 = (what: "netV" | "elementI", a: number, b: number): number => {
  const tol = (what === "netV" ? 100e-6 : 1e-9) + 1e-3 * Math.max(Math.abs(a), Math.abs(b));
  if (Number.isNaN(a) && Number.isNaN(b)) return 0;
  return Math.abs(a - b) / tol;
};

function routeOf(run: FrameRun): string {
  if (run.state === "ran") return "core";
  if (run.state === "declined") return `classic (${run.at}: ${run.reasons.join(", ")})`;
  return `threw (${run.error})`;
}

/**
 * Where `b` differs from `a`. Values: the worst instant per key; edges: per slot the count, and the worst time
 * among the edges both runs have (matched in order). A run that only has readings at its end (a whole-run frame) is
 * compared there alone.
 */
export function compareFrameRuns(a: FrameRun, b: FrameRun, edgeTolS = 5e-6): FrameFinding[] {
  if (a.state !== "ran" || b.state !== "ran") {
    const ra = routeOf(a);
    const rb = routeOf(b);
    return ra === rb ? [] : [{ kind: "route", a: ra, b: rb }];
  }
  const findings: FrameFinding[] = [];
  const pairs: [FrameReading, FrameReading][] = [];
  const bAt = new Map(b.readings.map((r) => [r.t.toPrecision(9), r]));
  for (const r of a.readings) {
    const o = bAt.get(r.t.toPrecision(9));
    if (o) pairs.push([r, o]);
  }
  for (const what of ["netV", "elementI"] as const) {
    const worst = new Map<string, FrameFinding & { kind: "value" }>();
    for (const [ra, rb] of pairs) {
      for (const key of new Set([...Object.keys(ra[what]), ...Object.keys(rb[what])])) {
        const va = ra[what][key] ?? Number.NaN;
        const vb = rb[what][key] ?? Number.NaN;
        const over = w0(what, va, vb);
        if (!(over <= 1)) {
          const prev = worst.get(key);
          if (!prev || over > prev.overW0 || Number.isNaN(over)) worst.set(key, { kind: "value", what, key, t: ra.t, a: va, b: vb, overW0: Number.isNaN(over) ? Infinity : over });
        }
      }
    }
    findings.push(...worst.values());
  }
  const digitalSeen = new Set<string>();
  for (const [ra, rb] of pairs) {
    for (const key of new Set([...Object.keys(ra.digitalState), ...Object.keys(rb.digitalState)])) {
      if (digitalSeen.has(key)) continue;
      const va = ra.digitalState[key];
      const vb = rb.digitalState[key];
      if (!Object.is(va, vb)) {
        digitalSeen.add(key);
        findings.push({ kind: "digital", key, t: ra.t, a: va, b: vb });
      }
    }
    if (ra.failures.join() !== rb.failures.join() && !findings.some((f) => f.kind === "failures")) {
      findings.push({ kind: "failures", t: ra.t, a: ra.failures, b: rb.failures });
    }
  }
  for (const key of new Set([...a.edges.keys(), ...b.edges.keys()])) {
    const ea = a.edges.get(key) ?? [];
    const eb = b.edges.get(key) ?? [];
    const n = Math.min(ea.length, eb.length);
    let worst: (FrameFinding & { kind: "edge-time" }) | undefined;
    let firstValueSplit = -1;
    for (let i = 0; i < n; i++) {
      if (!Object.is(ea[i]!.value, eb[i]!.value) && firstValueSplit < 0) firstValueSplit = i;
      const dt = Math.abs(ea[i]!.t - eb[i]!.t);
      if (dt > edgeTolS && (!worst || dt > worst.dt)) worst = { kind: "edge-time", key, index: i, ta: ea[i]!.t, tb: eb[i]!.t, dt };
    }
    if (ea.length !== eb.length || firstValueSplit >= 0) {
      const at = firstValueSplit >= 0 ? firstValueSplit : n;
      findings.push({ kind: "edge-count", key, a: ea.length, b: eb.length, firstAt: (ea[at] ?? eb[at])?.t ?? Number.NaN });
    }
    if (worst) findings.push(worst);
  }
  return findings;
}

/** One line per finding, for a table. */
export function describeFinding(f: FrameFinding): string {
  const us = (s: number) => `${(s * 1e6).toFixed(1)} us`;
  switch (f.kind) {
    case "value":
      return `${f.what} ${f.key} at ${f.t.toFixed(4)} s: ${f.a.toPrecision(6)} vs ${f.b.toPrecision(6)} (${f.overW0.toPrecision(3)} W0)`;
    case "digital":
      return `digital ${f.key} at ${f.t.toFixed(4)} s: ${String(f.a)} vs ${String(f.b)}`;
    case "failures":
      return `failures at ${f.t.toFixed(4)} s: [${f.a.join(" ")}] vs [${f.b.join(" ")}]`;
    case "edge-count":
      return `edges ${f.key}: ${f.a} vs ${f.b} (first split near ${f.firstAt.toFixed(6)} s)`;
    case "edge-time":
      return `edge ${f.key} #${f.index}: ${f.ta.toFixed(7)} vs ${f.tb.toFixed(7)} s (${us(f.dt)})`;
    case "route":
      return `route: ${f.a} vs ${f.b}`;
  }
}
