/**
 * W6-A1 stand-in for classic's src/sim/engine/amd-ordering.ts: `amdOrder`
 * runs the core's AMD (core/src/full/amd.rs) through the `full-test`
 * module. Aliased in place of classic's module for the W6-A1 suite files
 * only (vitest.core-suites.config.ts).
 */
import { core, withF64 } from "./core-linear.js";

export function amdOrder(n: number, adjPtr: Int32Array, adjIdx: Int32Array): Int32Array {
  const nnz = adjIdx.length;
  const out = core.bo_alloc(Math.max(n, 1));
  try {
    const status = withF64(adjPtr, (ptrP) =>
      withF64(nnz === 0 ? [0] : adjIdx, (idxP) => core.full_amd_order(n, ptrP, idxP, nnz, out)),
    );
    if (status !== 0) throw new Error("amdOrder: the core's AMD rejected the graph");
    const order = new Int32Array(n);
    const view = new Float64Array(core.memory.buffer, out, n);
    for (let i = 0; i < n; i++) order[i] = view[i];
    return order;
  } finally {
    core.bo_free(out, Math.max(n, 1));
  }
}
