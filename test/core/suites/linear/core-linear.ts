/**
 * W6-A1: the core's full-matrix linear backends (core/src/full: amd.rs,
 * dense.rs, sparse.rs), driven through the `full-test` module's exports
 * (core/src/full/abi.rs). The stand-ins beside this file (amd-ordering.ts,
 * mna.ts, sparse-mna.ts, linear-system.ts) are aliased by
 * vitest.core-suites.config.ts in place of classic's modules of the same
 * names, for the four W6-A1 suite files only, so those files' cases run on
 * the core's code with not one line of the suites edited.
 *
 * The module is `src/core/brownout-core.full-test.wasm`, which
 * `node scripts/build-core.mjs --full-test` builds (the core-suites
 * globalSetup runs it, test/setup/build-core-full-test.ts). It is never
 * shipped: the shipped module has no `full_*` export.
 *
 * Everything crosses as an f64, indices included, so a NaN or fractional
 * stamp index reaches the core as classic would see it (wasm's own i32
 * coercion would turn a NaN into 0 on the way in).
 */
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";

interface FullTestExports {
  readonly memory: { readonly buffer: ArrayBuffer };
  bo_alloc(lenF64: number): number;
  bo_free(ptr: number, lenF64: number): void;
  full_amd_order(n: number, adjPtr: number, adjIdx: number, nnz: number, out: number): number;
  full_sparse_threshold(): number;
  full_sys_create(size: number, mode: number): number;
  full_sys_destroy(h: number): void;
  full_sys_backend(h: number): number;
  full_sys_clear(h: number): void;
  full_sys_add(h: number, row: number, col: number, val: number): void;
  full_sys_add_b(h: number, row: number, val: number): void;
  full_sys_capture_base(h: number): void;
  full_sys_reset_to_base(h: number): void;
  full_sys_pattern_checkpoint(h: number): number;
  full_sys_restore_pattern_checkpoint(h: number, checkpoint: number): void;
  full_sys_invalidate_factorization(h: number): void;
  full_sys_solve(h: number): number;
  full_sys_solve_rhs(h: number, rhs: number, len: number): number;
  full_sys_x_ptr(h: number): number;
  full_sys_info(h: number): number;
  full_sys_error_ptr(h: number): number;
  full_sys_error_len(h: number): number;
}

/** The global `WebAssembly`, typed locally (this package has no DOM lib; see src/core/wasm.ts's header). */
interface WasmGlobal {
  Module: new (bytes: Uint8Array) => object;
  Instance: new (module: object, imports: object) => { exports: unknown };
}

const WASM_PATH = fileURLToPath(new URL("../../../../src/core/brownout-core.full-test.wasm", import.meta.url));

function instantiate(): FullTestExports {
  let bytes: Uint8Array;
  try {
    bytes = readFileSync(WASM_PATH);
  } catch (err) {
    throw new Error(
      `the core's full-test module is missing (${WASM_PATH}): run \`node scripts/build-core.mjs --full-test\` ` +
        `(${err instanceof Error ? err.message : String(err)})`,
    );
  }
  const wasm = (globalThis as unknown as { WebAssembly: WasmGlobal }).WebAssembly;
  const instance = new wasm.Instance(new wasm.Module(bytes), { env: { bo_host_now_ms: () => 0 } });
  return instance.exports as FullTestExports;
}

/** The one instance every stand-in in this process shares. */
export const core: FullTestExports = instantiate();

/** A fresh f64 view (a call may have grown memory since the last one). */
export function f64(ptr: number, len: number): Float64Array {
  return new Float64Array(core.memory.buffer, ptr, len);
}

/** Copy `values` into a scratch buffer, run `body` with its pointer, free it. */
export function withF64<T>(values: ArrayLike<number>, body: (ptr: number) => T): T {
  const len = values.length;
  const ptr = core.bo_alloc(len);
  try {
    const view = f64(ptr, len);
    for (let i = 0; i < len; i++) view[i] = Number(values[i] ?? 0);
    return body(ptr);
  } finally {
    core.bo_free(ptr, len);
  }
}

/** Backend modes of `full_sys_create`. */
export const MODE_AUTO = 0;
export const MODE_DENSE = 1;
export const MODE_SPARSE = 2;
/** `full_sys_backend`'s answers. */
export const BACKEND_DENSE = 1;
export const BACKEND_SPARSE = 2;

// A system lives in the core until its stand-in is collected; the suites
// never dispose of one by hand (classic's classes have no dispose).
const registry = new FinalizationRegistry<number>((h) => core.full_sys_destroy(h));

/** Same shape as classic's `MnaSolveInfo` (mna.ts). */
export interface CoreSolveInfo {
  singular: boolean;
  illConditioned: boolean;
  rank: number;
  minScaledPivot: number;
  relativeResidual: number;
  nonFinite: boolean;
}

/**
 * One core system behind classic's `LinearSystem` surface. The dense and
 * sparse stand-ins (mna.ts, sparse-mna.ts) are its subclasses, so
 * `instanceof` tells them apart as it does classic's two classes.
 */
export class CoreSystem {
  readonly size: number;
  /** @internal The core's handle (a pointer into its memory). */
  readonly handle: number;

  protected constructor(size: number, mode: number, handle?: number) {
    this.size = size;
    this.handle = handle ?? core.full_sys_create(size, mode);
    registry.register(this, this.handle);
  }

  private info(): Float64Array {
    return f64(core.full_sys_info(this.handle), 9);
  }

  /** Diagnostics for the most recent factorise or solve. */
  get lastSolveInfo(): CoreSolveInfo {
    const v = this.info();
    return {
      singular: v[0] !== 0,
      illConditioned: v[1] !== 0,
      rank: v[2],
      minScaledPivot: v[3],
      relativeResidual: v[4],
      nonFinite: v[5] !== 0,
    };
  }

  get factorizationCount(): number {
    return this.info()[6];
  }

  get factorizationReuseCount(): number {
    return this.info()[7];
  }

  /** @internal Numeric-only replays (sparse only; always 0 on dense). */
  protected replayCount(): number {
    return this.info()[8];
  }

  clear(): void {
    core.full_sys_clear(this.handle);
  }

  add(row: number, col: number, val: number): void {
    core.full_sys_add(this.handle, row, col, val);
  }

  addB(row: number, val: number): void {
    core.full_sys_add_b(this.handle, row, val);
  }

  captureBase(): void {
    core.full_sys_capture_base(this.handle);
  }

  resetToBase(): void {
    core.full_sys_reset_to_base(this.handle);
  }

  solve(): Float64Array {
    const len = core.full_sys_solve(this.handle);
    return new Float64Array(f64(core.full_sys_x_ptr(this.handle), len));
  }

  solveRhs(rhs: ArrayLike<number>): Float64Array {
    const len = withF64(rhs, (ptr) => core.full_sys_solve_rhs(this.handle, ptr, rhs.length));
    if (len < 0) {
      const bytes = new Uint8Array(core.memory.buffer, core.full_sys_error_ptr(this.handle), core.full_sys_error_len(this.handle));
      throw new RangeError(new TextDecoder().decode(bytes));
    }
    return new Float64Array(f64(core.full_sys_x_ptr(this.handle), len));
  }
}
