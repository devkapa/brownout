/**
 * W6-A1 item 2: a full solve equals exact mode on the identity set (plan
 * 1.0.0 row W6-A1). Every fixture of test/fixtures/core (the identity
 * script's fixture set, scripts/perf/identity.ts) loads under exact mode
 * (noSolutionCache + noRailShortcut, identity-lib's OPTION_SETS "exact") in
 * the `full-test` module, and runs its phases at 1/60 s frames. After load
 * and after every frame the engine's node voltages are read, then the full
 * path solves the same state (`full_engine_solve`, core/src/full/assemble.rs:
 * every static partition in one full::LinearSystem, Newton from 0 V), and
 * every node the full system solves must agree within W0 (R172: 100 uV +
 * 1e-3 |v|).
 *
 * Nodes outside the full system read NaN and are not compared: fixed nodes,
 * and the nodes of stepped and closed-form partitions (their integrator's
 * state; see `PartitionedSolver::full_solve`). The SAP-1 identity boards
 * live outside the repo: with FULL_PARITY_BOARDS set to the identity boards
 * directory they run too (3 s each, every 7th frame).
 *
 * Boards that differ are listed in KNOWN with the reason (R174 where a fine
 * reference decides); an unexplained difference fails the test.
 */
import { existsSync, readFileSync, readdirSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { afterAll, beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { CoreUnsupportedError } from "../../src/core/errors.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { __resetCoreForTest, copyF64, coreCall, initCore, readCoreErrorMessage, type CoreExports } from "../../src/core/wasm.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

const WASM_PATH = fileURLToPath(new URL("../../src/core/brownout-core.full-test.wasm", import.meta.url));
const FIXTURE_DIR = fileURLToPath(new URL("../fixtures/core", import.meta.url));
const EXACT = { noSolutionCache: true, noRailShortcut: true } as const;
const FRAME_S = 1 / 60;
const MIN_SECONDS = 0.1;

/** Boards whose full solve differs from exact mode, each with its reason. */
const KNOWN: Readonly<Record<string, string>> = {};

interface Phase {
  readonly set?: readonly { readonly id: string; readonly params: Readonly<Record<string, number | string>> }[];
  readonly durationS: number;
}
interface Sidecar {
  readonly status?: string;
  readonly durationS?: number;
  readonly phases?: readonly Phase[];
}
interface FullExports {
  readonly memory: { readonly buffer: ArrayBuffer };
  bo_alloc(len: number): number;
  bo_free(ptr: number, len: number): void;
  bo_engine_node_count(h: number): number;
  bo_engine_node_voltages(h: number): number;
  bo_engine_advance(h: number, t: number): number;
  full_engine_solve(h: number, cold: number, out: number, n: number): number;
  full_engine_error_ptr(): number;
  full_engine_error_len(): number;
}

interface Result {
  readonly name: string;
  readonly declined?: string;
  readonly error?: string;
  readonly readings: number;
  readonly compared: number;
  readonly iterations: number;
  readonly worst?: { readonly at: string; readonly node: number; readonly exact: number; readonly full: number; readonly excess: number };
}

function withPhase0(circuit: SimCircuit, phases: readonly Phase[] | undefined): SimCircuit {
  const set = phases?.[0]?.set;
  if (!set || set.length === 0) return circuit;
  const components = circuit.components.map((c) => ({ ...c }));
  for (const o of set) {
    const c = components.find((x) => x.id === o.id);
    if (c) c.params = { ...c.params, ...o.params };
  }
  return { ...circuit, components };
}

/** The full solve of the engine's present state against its node voltages; returns the worst excess over W0. */
function compareNow(ex: FullExports, handle: number, at: string, acc: { compared: number; iterations: number; worst?: Result["worst"] }): string | undefined {
  const n = ex.bo_engine_node_count(handle);
  const exact = Float64Array.from(copyF64(ex as unknown as CoreExports, ex.bo_engine_node_voltages(handle), n));
  const ptr = ex.bo_alloc(Math.max(n, 1));
  try {
    const it = ex.full_engine_solve(handle, 1, ptr, n);
    if (it === -2) {
      const bytes = new Uint8Array(ex.memory.buffer, ex.full_engine_error_ptr(), ex.full_engine_error_len());
      return `${at}: ${new TextDecoder().decode(bytes)}`;
    }
    if (it < 0) return `${at}: full_engine_solve returned ${String(it)}`;
    acc.iterations += it;
    const full = copyF64(ex as unknown as CoreExports, ptr, n);
    for (let k = 0; k < n; k += 1) {
      const f = full[k]!;
      if (Number.isNaN(f)) continue;
      const v = exact[k]!;
      acc.compared += 1;
      const excess = Math.abs(f - v) - (100e-6 + 1e-3 * Math.abs(v));
      if (!Number.isFinite(f) || (excess > 0 && (acc.worst === undefined || excess > acc.worst.excess))) {
        acc.worst = { at, node: k, exact: v, full: f, excess: Number.isFinite(excess) ? excess : Infinity };
      }
    }
    return undefined;
  } finally {
    ex.bo_free(ptr, Math.max(n, 1));
  }
}

function run(name: string, circuit: SimCircuit, seconds: number, phases: readonly Phase[] | undefined, readEvery: number, bench?: (e: CoreEngine) => void): Result {
  const engine = new CoreEngine();
  try {
    engine.load(withPhase0(circuit, phases), CORE_IMPLEMENTED_KINDS, EXACT);
  } catch (err) {
    if (err instanceof CoreUnsupportedError) return { name, declined: err.message, readings: 0, compared: 0, iterations: 0 };
    return { name, error: `load: ${String(err)}`, readings: 0, compared: 0, iterations: 0 };
  }
  try {
    bench?.(engine);
    const handle = (engine as unknown as { _handle: number })._handle;
    const acc: { compared: number; iterations: number; worst?: Result["worst"] } = { compared: 0, iterations: 0 };
    let readings = 0;
    const read = (at: string): string | undefined => {
      readings += 1;
      return coreCall((ex) => compareNow(ex as unknown as FullExports, handle, at, acc));
    };
    let failure = read("load");
    // Phase starts (phase 0's params went in before load) and the frame ends.
    const starts: { at: number; index: number }[] = [];
    let total = 0;
    for (let i = 0; i < (phases?.length ?? 0); i += 1) {
      if (i > 0) starts.push({ at: total, index: i });
      total += phases![i]!.durationS;
    }
    const end = Math.max(seconds, total);
    const times = new Set<number>();
    for (let k = 1; k * FRAME_S < end - 1e-12; k += 1) times.add(k * FRAME_S);
    for (const s of starts) times.add(s.at);
    times.add(end);
    let next = 0;
    let frame = 0;
    for (const t of [...times].sort((a, b) => a - b)) {
      if (failure) break;
      const code = coreCall((ex) => {
        const c = (ex as unknown as FullExports).bo_engine_advance(handle, t);
        return c === 0 ? "" : `advance to ${String(t)}: code ${String(c)} ${readCoreErrorMessage(ex)}`;
      });
      if (code) return { name, error: code, readings, compared: acc.compared, iterations: acc.iterations };
      frame += 1;
      if (frame % readEvery === 0 || t === end) failure = read(`t=${t.toFixed(4)}`);
      while (next < starts.length && Math.abs(starts[next]!.at - t) <= 1e-12) {
        const set = phases![starts[next]!.index]!.set ?? [];
        next += 1;
        if (set.length > 0) {
          engine.setParams(set.map((s) => ({ componentId: s.id, params: s.params })));
          failure ??= read(`set at t=${t.toFixed(4)}`);
        }
      }
    }
    return { name, readings, compared: acc.compared, iterations: acc.iterations, ...(failure ? { error: failure } : {}), ...(acc.worst ? { worst: acc.worst } : {}) };
  } finally {
    engine.dispose();
  }
}

const results: Result[] = [];

beforeAll(async () => {
  __resetCoreForTest();
  const api = (globalThis as unknown as { WebAssembly: { compile(b: Uint8Array): Promise<object> } }).WebAssembly;
  await initCore(await api.compile(readFileSync(WASM_PATH)));
});

afterAll(() => {
  __resetCoreForTest();
});

describe("a full solve equals exact mode on the identity set (W6-A1)", () => {
  const files = readdirSync(FIXTURE_DIR).filter((f) => f.endsWith(".sim.json")).sort();

  it("every identity fixture's full solve agrees with exact mode within W0", () => {
    for (const file of files) {
      const base = file.replace(/\.sim\.json$/, "");
      const circuit = JSON.parse(readFileSync(path.join(FIXTURE_DIR, file), "utf8")) as SimCircuit;
      const sidecarPath = path.join(FIXTURE_DIR, `${base}.expected.json`);
      const sidecar: Sidecar = existsSync(sidecarPath) ? (JSON.parse(readFileSync(sidecarPath, "utf8")) as Sidecar) : {};
      const r = run(base, circuit, Math.max(MIN_SECONDS, sidecar.durationS ?? 0), sidecar.phases, 1);
      results.push(r);
      if (r.declined !== undefined) expect(sidecar.status, `${base} declined: ${r.declined}`).toBe("core-declined");
    }
    const bad = results.filter((r) => (r.error !== undefined || r.worst !== undefined) && KNOWN[r.name] === undefined);
    const lines = bad.map((r) => `${r.name}: ${r.error ?? ""} ${r.worst ? `${r.worst.at} node ${String(r.worst.node)} exact ${String(r.worst.exact)} full ${String(r.worst.full)} (over W0 by ${r.worst.excess.toExponential(2)})` : ""}`);
    if (process.env.FULL_PARITY_REPORT) {
      for (const r of results) process.stdout.write(`${r.name}\t${r.declined !== undefined ? "declined" : r.error !== undefined ? "ERROR" : r.worst ? "DIFFERS" : "ok"}\treadings ${String(r.readings)}\tcompared ${String(r.compared)}\titer ${String(r.iterations)}\n`);
    }
    expect(lines, lines.join("\n")).toEqual([]);
    // A pass has to mean something: most fixtures compared real nodes.
    const compared = results.filter((r) => r.compared > 0).length;
    expect(compared).toBeGreaterThan(files.length / 2);
  }, 600_000);

  const boards = process.env.FULL_PARITY_BOARDS;
  it.skipIf(!boards)("the SAP-1 identity boards' full solve agrees with exact mode within W0", async () => {
    const { programNibbles } = await import("../../scripts/perf/boards.js");
    for (const file of readdirSync(boards!).filter((f) => f.endsWith(".sim.json")).sort()) {
      const circuit = JSON.parse(readFileSync(path.join(boards!, file), "utf8")) as SimCircuit & { bench?: { program: Record<string, number>; ramLo: string; ramHi: string } };
      const bench = circuit.bench;
      const r = run(file, circuit, 3, undefined, 7, bench ? (e) => {
        e.setMemoryContents(bench.ramLo, programNibbles(bench.program, 0));
        e.setMemoryContents(bench.ramHi, programNibbles(bench.program, 4));
      } : undefined);
      process.stdout.write(`${r.name}\t${r.declined ?? r.error ?? (r.worst ? JSON.stringify(r.worst) : "ok")}\treadings ${String(r.readings)}\tcompared ${String(r.compared)}\n`);
      expect(r.declined).toBeUndefined();
      expect(r.error ?? r.worst ?? null, r.name).toBeNull();
    }
  }, 1_800_000);
});
