/**
 * W6-A1 stand-in for classic's src/sim/engine/sparse-mna.ts: `SparseMNA`
 * is the core's Gilbert-Peierls LU over AMD (core/src/full/sparse.rs)
 * behind classic's surface, pattern checkpoints and the numeric-only
 * refactorisation counter included. Aliased for the W6-A1 suite files only.
 */
import { CoreSystem, MODE_SPARSE, core } from "./core-linear.js";

export class SparseMNA extends CoreSystem {
  readonly backend = "sparse" as const;
  constructor(size: number) {
    super(size, MODE_SPARSE);
  }
  get refactorizationCount(): number {
    return this.replayCount();
  }
  patternCheckpoint(): number {
    return core.full_sys_pattern_checkpoint(this.handle);
  }
  restorePatternCheckpoint(checkpoint: number): void {
    core.full_sys_restore_pattern_checkpoint(this.handle, checkpoint);
  }
  invalidateFactorization(): void {
    core.full_sys_invalidate_factorization(this.handle);
  }
}
