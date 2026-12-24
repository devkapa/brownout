/**
 * W6-A1 stand-in for classic's src/sim/engine/linear-system.ts: the same
 * size rule and test override, returning the core-backed stand-ins.
 * Aliased for the W6-A1 suite files only (vitest.core-suites.config.ts).
 */
import { core } from "./core-linear.js";
import { MNA } from "./mna.js";
import { SparseMNA } from "./sparse-mna.js";

export type LinearSystem = MNA | SparseMNA;
export type LinearBackendMode = "auto" | "dense" | "sparse";

/** The core's threshold, read from the module so the two cannot drift. */
export const SPARSE_BACKEND_THRESHOLD: number = core.full_sparse_threshold();

let forcedBackend: LinearBackendMode | null = null;

export function setLinearSystemBackendForTests(mode: LinearBackendMode | null): void {
  forcedBackend = mode;
}

function resolveBackendMode(): LinearBackendMode {
  if (forcedBackend && forcedBackend !== "auto") return forcedBackend;
  if (typeof process !== "undefined" && process.env) {
    const env = process.env.SIMCORE_LINEAR_BACKEND;
    if (env === "dense" || env === "sparse") return env;
  }
  return "auto";
}

export function createLinearSystem(size: number): LinearSystem {
  const mode = resolveBackendMode();
  if (mode === "dense") return new MNA(size);
  if (mode === "sparse") return new SparseMNA(size);
  return size >= SPARSE_BACKEND_THRESHOLD ? new SparseMNA(size) : new MNA(size);
}
