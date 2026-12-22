/**
 * Stepping for hosts whose step size the caller fixed: HeadlessRunner with
 * `adaptive: false`, the analysis runners and SPICE `.tran`.
 *
 * A step the engine cannot solve is not always a circuit it cannot simulate.
 * A blinker's transistors snap over at an instant, and the engine only solves
 * across that instant in a step short enough to say when it was
 * (SimEngine._settleSwitching). An adaptive host shortens its step until one
 * succeeds; a fixed one has a grid to keep. So only a step that fails is
 * divided, and its last sub-step ends exactly on the grid point.
 */
import type { SimEngine } from "./engine/sim-engine.js";

/** The shortest sub-step: H_MIN of the adaptive hosts (src/host/headless.ts). */
const MIN_SUB_STEP_S = 1e-8;
/** Attempts per grid step. A flip takes about 60, most of them closing in on its instant. */
const MAX_SUB_STEPS = 1_000;

export interface FixedStepResult {
  converged: boolean;
  /** Solves the engine could not converge, the whole step included. */
  failures: number;
}

/**
 * Advance `engine` by exactly `h`. A step that converges whole is one plain
 * engine.step(h).
 *
 * On failure the engine is left at the last instant it solved, which may be
 * inside the step, with lastConverged false. It is not rewound: the sub-steps
 * that succeeded have run any microcontroller forward with the circuit, and a
 * microcontroller cannot be rewound.
 */
export function advanceFixedStep(engine: SimEngine, h: number): FixedStepResult {
  const end = engine.simTime + h;
  engine.step(h);
  if (engine.lastConverged) return { converged: true, failures: 0 };

  let failures = 1;
  let remaining = h;
  let subStep = h / 4;
  for (let i = 0; i < MAX_SUB_STEPS; i++) {
    const attempt = Math.min(remaining, Math.max(MIN_SUB_STEP_S, subStep));
    // What made the whole step fail is a jump, and trapezoidal history must
    // not carry across one. Inert under backward Euler.
    engine.markDiscontinuity();
    engine.step(attempt);
    if (!engine.lastConverged) {
      failures += 1;
      if (attempt <= MIN_SUB_STEP_S) break;
      subStep = attempt / 4;
      continue;
    }
    remaining -= attempt;
    // Rounding dust from the subtractions, not an interval to solve.
    if (remaining <= h * 1e-12) {
      engine.simTime = end;
      engine.markDiscontinuity();
      return { converged: true, failures };
    }
    subStep = attempt * 2;
  }
  return { converged: false, failures };
}
