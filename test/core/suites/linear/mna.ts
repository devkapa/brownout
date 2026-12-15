/**
 * W6-A1 stand-in for classic's src/sim/engine/mna.ts: `MNA` is the core's
 * dense equilibrated LU (core/src/full/dense.rs) behind classic's surface.
 * Aliased for the W6-A1 suite files only (vitest.core-suites.config.ts).
 */
import { CoreSystem, MODE_DENSE, type CoreSolveInfo } from "./core-linear.js";

export const RESIDUAL_SCALE_FLOOR = 1e-300;
export type MnaSolveInfo = CoreSolveInfo;

export class MNA extends CoreSystem {
  readonly backend = "dense" as const;
  constructor(size: number) {
    super(size, MODE_DENSE);
  }
}
