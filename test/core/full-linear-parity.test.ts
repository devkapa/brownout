/**
 * W6-A1: the core's full-matrix linear backends (core/src/full: amd.rs,
 * dense.rs, sparse.rs) against classic's (amd-ordering.ts, mna.ts,
 * sparse-mna.ts), run side by side on the same inputs. The ports follow
 * classic's arithmetic order line for line, so the AMD orders must be the
 * same permutation and the solutions the same bits; R172's W0 band is the
 * floor the full path is held to, and a mismatch inside it still fails here
 * because a line-for-line port has no reason to round differently.
 *
 * The core side is the test-only `full-test` module (core-linear.ts), built
 * by this project's globalSetup (test/setup/build-core-full-test.ts).
 */
import { describe, expect, it } from "vitest";
import { amdOrder as classicAmd } from "../../src/sim/engine/amd-ordering.js";
import { MNA as ClassicMNA } from "../../src/sim/engine/mna.js";
import { SparseMNA as ClassicSparse } from "../../src/sim/engine/sparse-mna.js";
import { amdOrder as coreAmd } from "./suites/linear/amd-ordering.js";
import { MNA as CoreMNA } from "./suites/linear/mna.js";
import { SparseMNA as CoreSparse } from "./suites/linear/sparse-mna.js";

type Edge = readonly [number, number];

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function csr(n: number, edges: readonly Edge[]): { adjPtr: Int32Array; adjIdx: Int32Array } {
  const sets = Array.from({ length: n }, () => new Set<number>());
  for (const [a, b] of edges) {
    if (a === b) continue;
    sets[a].add(b);
    sets[b].add(a);
  }
  const adjPtr = new Int32Array(n + 1);
  const flat: number[] = [];
  for (let v = 0; v < n; v++) {
    const sorted = [...sets[v]].sort((x, y) => x - y);
    flat.push(...sorted);
    adjPtr[v + 1] = flat.length;
  }
  return { adjPtr, adjIdx: Int32Array.from(flat) };
}

const path = (n: number): Edge[] => Array.from({ length: n - 1 }, (_, i) => [i, i + 1] as const);
const star = (n: number): Edge[] => Array.from({ length: n - 1 }, (_, i) => [0, i + 1] as const);
function grid(w: number, h: number): Edge[] {
  const e: Edge[] = [];
  for (let y = 0; y < h; y++)
    for (let x = 0; x < w; x++) {
      if (x + 1 < w) e.push([y * w + x, y * w + x + 1]);
      if (y + 1 < h) e.push([y * w + x, (y + 1) * w + x]);
    }
  return e;
}
function clique(n: number): Edge[] {
  const e: Edge[] = [];
  for (let a = 0; a < n; a++) for (let b = a + 1; b < n; b++) e.push([a, b]);
  return e;
}
function random(n: number, m: number, seed: number): Edge[] {
  const rnd = mulberry32(seed);
  return Array.from({ length: m }, () => [Math.floor(rnd() * n), Math.floor(rnd() * n)] as const);
}
/** A hub joined to every vertex of a ladder: AMD's dense-row deferral. */
function hubbedLadder(n: number): Edge[] {
  return [...path(n - 1), ...Array.from({ length: n - 1 }, (_, i) => [n - 1, i] as const)];
}

const GRAPHS: ReadonlyArray<readonly [string, number, Edge[]]> = [
  ["empty", 0, []],
  ["singleton", 1, []],
  ["path 40", 40, path(40)],
  ["star 30", 30, star(30)],
  ["grid 12x12", 144, grid(12, 12)],
  ["grid 31x7", 217, grid(31, 7)],
  ["clique 9", 9, clique(9)],
  ["random 200/600 seed 1", 200, random(200, 600, 1)],
  ["random 500/900 seed 7", 500, random(500, 900, 7)],
  ["random 60/40 seed 3 (disconnected)", 60, random(60, 40, 3)],
  ["hubbed ladder 120", 120, hubbedLadder(120)],
];

describe("W6-A1 parity: the core's AMD orders as classic's", () => {
  for (const [name, n, edges] of GRAPHS) {
    it(`${name}: the same permutation`, () => {
      const { adjPtr, adjIdx } = csr(n, edges);
      expect([...coreAmd(n, adjPtr, adjIdx)]).toEqual([...classicAmd(n, adjPtr, adjIdx)]);
    });
  }
});

interface Stamp {
  readonly row: number;
  readonly col: number;
  readonly val: number;
}

/** An MNA-shaped system: conductances on `edges`, a source branch, ground leaks. */
function mnaStamps(n: number, edges: readonly Edge[], seed: number): { size: number; g: Stamp[]; b: [number, number][] } {
  const rnd = mulberry32(seed);
  const size = n + 1;
  const g: Stamp[] = [];
  const conduct = (a: number, b: number, y: number): void => {
    g.push({ row: a, col: a, val: y }, { row: b, col: b, val: y }, { row: a, col: b, val: -y }, { row: b, col: a, val: -y });
  };
  for (const [a, b] of edges) if (a !== b) conduct(a, b, 10 ** (-6 + 9 * rnd()));
  for (let v = 0; v < n; v++) g.push({ row: v, col: v, val: 1e-9 * (1 + rnd()) });
  // A voltage source from node 0 to ground: branch row n (classic's layout).
  g.push({ row: 0, col: n, val: 1 }, { row: n, col: 0, val: 1 });
  const b: [number, number][] = [[n, 5]];
  for (let k = 0; k < 4 && n > 1; k++) b.push([Math.floor(rnd() * n), 1e-3 * (rnd() - 0.5)]);
  return { size, g, b };
}

interface Surface {
  add(row: number, col: number, val: number): void;
  addB(row: number, val: number): void;
  solve(): Float64Array;
  lastSolveInfo: { rank: number; singular: boolean; relativeResidual: number };
}

function run(sys: Surface, s: ReturnType<typeof mnaStamps>): { x: number[]; rank: number; singular: boolean } {
  for (const { row, col, val } of s.g) sys.add(row, col, val);
  for (const [row, val] of s.b) sys.addB(row, val);
  const x = [...sys.solve()];
  return { x, rank: sys.lastSolveInfo.rank, singular: sys.lastSolveInfo.singular };
}

const SOLVE_CASES = GRAPHS.filter(([, n]) => n >= 2);

describe("W6-A1 parity: the core's dense and sparse LU solve as classic's, bit for bit", () => {
  for (const [name, n, edges] of SOLVE_CASES) {
    it(`${name}: dense`, () => {
      const s = mnaStamps(n, edges, n * 31 + 5);
      expect(run(new CoreMNA(s.size), s)).toEqual(run(new ClassicMNA(s.size), s));
    });
    it(`${name}: sparse`, () => {
      const s = mnaStamps(n, edges, n * 31 + 5);
      expect(run(new CoreSparse(s.size), s)).toEqual(run(new ClassicSparse(s.size), s));
    });
  }

  it("a sparse system restamped value-only between solves (the refactorisation fast path) stays identical", () => {
    const [, n, edges] = GRAPHS[4];
    const core = new CoreSparse(n + 1);
    const classic = new ClassicSparse(n + 1);
    for (let pass = 0; pass < 4; pass++) {
      const s = mnaStamps(n, edges, 100 + pass);
      core.clear();
      classic.clear();
      expect(run(core, s)).toEqual(run(classic, s));
    }
    expect(core.refactorizationCount).toBe(classic.refactorizationCount);
    expect(core.factorizationCount).toBe(classic.factorizationCount);
  });
});
