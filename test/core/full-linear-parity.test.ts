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

/** Two hubs, each joined to every vertex of a ladder (and to each other): two dense rows at once. */
function twoHubLadder(n: number): Edge[] {
  const m = n - 2;
  return [...path(m), ...Array.from({ length: m }, (_, i) => [m, i] as const), ...Array.from({ length: m }, (_, i) => [m + 1, i] as const), [m, m + 1]];
}
/** Three hubs on a 10 x 10 grid, each joined to every grid vertex and to each other (degree 102 > 10 sqrt(103)). */
function threeHubGrid(): Edge[] {
  const e = grid(10, 10);
  for (let h = 100; h < 103; h++) {
    for (let v = 0; v < 100; v++) e.push([h, v]);
    for (let g = h + 1; g < 103; g++) e.push([h, g]);
  }
  return e;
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
  ["two-hub ladder 150", 150, twoHubLadder(150)],
  ["three-hub grid 10x10", 103, threeHubGrid()],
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
  clear(): void;
  solve(): Float64Array;
  captureBase(): void;
  resetToBase(): void;
  readonly factorizationCount: number;
  readonly factorizationReuseCount: number;
  readonly refactorizationCount?: number;
  readonly lastSolveInfo: {
    readonly rank: number;
    readonly singular: boolean;
    readonly illConditioned: boolean;
    readonly minScaledPivot: number;
    readonly relativeResidual: number;
    readonly nonFinite: boolean;
  };
}

/** Every solve diagnostic and counter a backend reports (compared bit for bit, NaN equal to NaN). */
function probe(sys: Surface): Record<string, unknown> {
  const i = sys.lastSolveInfo;
  return {
    rank: i.rank,
    singular: i.singular,
    illConditioned: i.illConditioned,
    minScaledPivot: i.minScaledPivot,
    relativeResidual: i.relativeResidual,
    nonFinite: i.nonFinite,
    factorizations: sys.factorizationCount,
    reuses: sys.factorizationReuseCount,
    refactorizations: sys.refactorizationCount ?? null,
  };
}

function run(sys: Surface, s: ReturnType<typeof mnaStamps>): Record<string, unknown> {
  for (const { row, col, val } of s.g) sys.add(row, col, val);
  for (const [row, val] of s.b) sys.addB(row, val);
  const x = [...sys.solve()];
  return { x, ...probe(sys) };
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

/**
 * The paths no case above reaches, each run on both backends from the same
 * script: every solve's x and every diagnostic and counter compared bit for
 * bit. Where a path is classic-internal (eliminate's pure-partial-pivoting
 * retry, refactor's abandon branches), classic's private method is wrapped
 * for the duration of the case, so the test proves classic took the path and
 * the core matched it there.
 */
type Script = (sys: Surface, solve: () => void) => void;

function drive(sys: Surface, script: Script): Record<string, unknown>[] {
  const out: Record<string, unknown>[] = [];
  script(sys, () => {
    const x = [...sys.solve()];
    out.push({ x, ...probe(sys) });
  });
  return out;
}

type Hooked = Record<string, (...args: unknown[]) => unknown>;
/** Runs `body` with classic's `method` (on `proto`) wrapped; returns body's result and every call's (args, return). */
function watching<T>(proto: object, method: string, body: () => T): { result: T; calls: { args: unknown[]; ret: unknown }[] } {
  const target = proto as Hooked;
  const original = target[method]!;
  const calls: { args: unknown[]; ret: unknown }[] = [];
  target[method] = function (this: unknown, ...args: unknown[]) {
    const ret = original.apply(this, args);
    calls.push({ args, ret });
    return ret;
  };
  try {
    return { result: body(), calls };
  } finally {
    target[method] = original;
  }
}

/** Wilkinson's growth matrix: 1 on the diagonal, -1 below it, 1 down the last column; growth 2^(n-1) under partial pivoting. */
function wilkinson(sys: Surface, n: number, scale = 1): void {
  for (let i = 0; i < n; i++) {
    sys.add(i, i, i === n - 1 ? 1 : scale);
    for (let j = 0; j < i; j++) sys.add(i, j, -scale);
    if (i !== n - 1) sys.add(i, n - 1, 1);
    sys.addB(i, 1 + i / n);
  }
}
/** A diagonally dominant system on Wilkinson's pattern (a clean, refactor-eligible factorization). */
function wilkinsonPatternDominant(sys: Surface, n: number): void {
  for (let i = 0; i < n; i++) {
    sys.add(i, i, 4 * n);
    for (let j = 0; j < i; j++) sys.add(i, j, -1);
    if (i !== n - 1) sys.add(i, n - 1, 1);
    sys.addB(i, 1 + i / n);
  }
}
/** A 4-unknown chain, diagonally dominant, `d` on the first diagonal. */
function chain4(sys: Surface, d: number, below = 1): void {
  sys.add(0, 0, d);
  sys.add(0, 1, 1);
  sys.add(1, 0, below);
  sys.add(1, 1, 4);
  sys.add(1, 2, 1);
  sys.add(2, 1, 1);
  sys.add(2, 2, 4);
  sys.add(2, 3, 1);
  sys.add(3, 2, 1);
  sys.add(3, 3, 4);
  for (let i = 0; i < 4; i++) sys.addB(i, i + 1);
}

const SPARSE_PROTO = ClassicSparse.prototype as object;

describe("W6-A1 parity: the paths the solve cases do not reach", () => {
  const both = (size: number, script: Script, dense = true): void => {
    expect(drive(new CoreSparse(size), script)).toEqual(drive(new ClassicSparse(size), script));
    if (dense) expect(drive(new CoreMNA(size), script)).toEqual(drive(new ClassicMNA(size), script));
  };

  it("element growth over 1e6 reruns the elimination with pure partial pivoting (eliminate(false))", () => {
    const script: Script = (s, solve) => {
      wilkinson(s, 24);
      solve();
      // The fallback leaves the factorization ineligible for a replay: the
      // next value-only restamp factors afresh (the refactorization count
      // shows it).
      s.clear();
      wilkinsonPatternDominant(s, 24);
      solve();
    };
    const { calls } = watching(SPARSE_PROTO, "eliminate", () => both(24, script));
    expect(calls.some((c) => c.args[0] === false), "classic reran eliminate(false)").toBe(true);
  });

  it("refactor abandons a replay on a pivot at or below the tolerance", () => {
    // Each column in turn restamped all zero (its slots kept): the replay's
    // pivot is 0 against a column maximum of 0, which only the tolerance
    // guard stops (the degradation test, 0 < 1e-6 * 0, does not), and on
    // the last column eliminated nothing downstream would catch it.
    const script: Script = (s, solve) => {
      for (let zero = 0; zero < 4; zero++) {
        s.clear();
        chain4(s, 4);
        solve();
        s.clear();
        chain4Zeroing(s, zero);
        solve();
      }
    };
    const { calls } = watching(SPARSE_PROTO, "refactor", () => both(4, script));
    expect(calls.map((c) => c.ret), "classic tried the replay and abandoned it").toContain(false);
  });

  it("refactor abandons a replay whose pivot degrades below 1e-6 of its column", () => {
    const script: Script = (s, solve) => {
      chain4(s, 4);
      solve();
      s.clear();
      chain4(s, 1e-9, 1);
      solve();
    };
    const { calls } = watching(SPARSE_PROTO, "refactor", () => both(4, script));
    expect(calls.map((c) => c.ret)).toContain(false);
  });

  it("refactor abandons a replay whose element growth passes 1e6, then the retry falls back to eliminate(false)", () => {
    const script: Script = (s, solve) => {
      wilkinsonPatternDominant(s, 24);
      solve();
      s.clear();
      wilkinson(s, 24);
      solve();
    };
    const r = watching(SPARSE_PROTO, "refactor", () => watching(SPARSE_PROTO, "eliminate", () => both(24, script, false)));
    expect(r.calls.map((c) => c.ret)).toContain(false);
    expect(r.result.calls.some((c) => c.args[0] === false)).toBe(true);
  });

  it("a successful replay, then the info of the solve after it", () => {
    both(4, (s, solve) => {
      for (const d of [4, 5, 6]) {
        s.clear();
        chain4(s, d);
        solve();
      }
    });
  });

  it("singular systems: all zero, rank one, a structurally empty row", () => {
    both(3, (s, solve) => solve());
    both(2, (s, solve) => {
      s.add(0, 0, 1);
      s.add(0, 1, 1);
      s.add(1, 0, 1);
      s.add(1, 1, 1);
      s.addB(0, 1);
      solve();
    });
    both(3, (s, solve) => {
      s.add(0, 0, 2);
      s.add(2, 2, 3);
      s.add(0, 2, 1);
      s.addB(1, 1);
      solve();
    });
  });

  it("NaN and Infinity stamps", () => {
    for (const bad of [NaN, Infinity, -Infinity]) {
      both(3, (s, solve) => {
        chain4Prefix(s);
        s.add(1, 1, bad);
        solve();
        // The same poisoned matrix again: NaN compares equal for reuse.
        solve();
      });
      both(3, (s, solve) => {
        chain4Prefix(s);
        s.addB(2, bad);
        solve();
      });
    }
  });

  it("captureBase and resetToBase", () => {
    both(4, (s, solve) => {
      chain4(s, 4);
      s.captureBase();
      s.add(3, 3, 2);
      s.addB(0, 5);
      solve();
      s.resetToBase();
      solve();
      s.add(0, 3, 0.5);
      solve();
      s.resetToBase();
      solve();
    });
  });

  it("restorePatternCheckpoint and invalidateFactorization", () => {
    const script = (s: CoreSparse | ClassicSparse, solve: () => void): void => {
      chain4(s, 4);
      const mark = s.patternCheckpoint();
      solve();
      s.add(0, 3, 0.25);
      s.add(3, 0, 0.25);
      solve();
      s.clear();
      s.restorePatternCheckpoint(mark);
      chain4(s, 4);
      solve();
      s.invalidateFactorization();
      solve();
      s.clear();
      chain4(s, 5);
      solve();
    };
    expect(drive(new CoreSparse(4), script as Script)).toEqual(drive(new ClassicSparse(4), script as Script));
  });

  it("the reuse path through new zero-valued slots", () => {
    both(4, (s, solve) => {
      chain4(s, 4);
      solve();
      // Same values, plus two new slots that hold an exact zero: the LU still applies.
      s.clear();
      chain4(s, 4);
      s.add(0, 2, 0);
      s.add(2, 0, 0.5);
      s.add(2, 0, -0.5);
      solve();
      // One of them now carries a value: the pattern is rebuilt.
      s.clear();
      chain4(s, 4);
      s.add(0, 2, 0.125);
      solve();
    });
  });
});

/** [`chain4`]'s pattern and values with column `zero` restamped as exact zeros. */
function chain4Zeroing(sys: Surface, zero: number): void {
  const cells: [number, number, number][] = [[0, 0, 4], [0, 1, 1], [1, 0, 1], [1, 1, 4], [1, 2, 1], [2, 1, 1], [2, 2, 4], [2, 3, 1], [3, 2, 1], [3, 3, 4]];
  for (const [r, c, v] of cells) sys.add(r, c, c === zero ? 0 : v);
  for (let i = 0; i < 4; i++) sys.addB(i, i + 1);
}

/** Three unknowns, diagonally dominant. */
function chain4Prefix(sys: Surface): void {
  sys.add(0, 0, 4);
  sys.add(0, 1, 1);
  sys.add(1, 0, 1);
  sys.add(1, 1, 4);
  sys.add(1, 2, 1);
  sys.add(2, 1, 1);
  sys.add(2, 2, 4);
  for (let i = 0; i < 3; i++) sys.addB(i, i + 1);
}
