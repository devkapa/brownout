/**
 * Stepping where the step size is given: for the hosts whose caller fixed it
 * (HeadlessRunner with `adaptive: false`, the analysis runners and SPICE
 * `.tran`), and for an interval the engine solves again for a board that reads
 * what it drives (pin-sync.ts).
 *
 * A step the engine cannot solve is not always a circuit it cannot simulate.
 * A blinker's transistors snap over at an instant, and the engine only solves
 * across that instant in a step short enough to say when it was
 * (SimEngine._settleSwitching). An adaptive host shortens its step until one
 * succeeds; a fixed one has a grid to keep. So only a step that fails is
 * divided, and its last sub-step ends exactly on the grid point.
 */
import type { SimEngine } from "./engine/sim-engine.js";
import { HOST_MIN_STEP_S, isAtHostFloor } from "./step-floor.js";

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

  const { converged, failures } = divideFailedStep(h, (attempt) => {
    engine.markDiscontinuity();
    engine.step(attempt);
    return engine.lastConverged;
  });
  if (converged) {
    engine.simTime = end;
    engine.markDiscontinuity();
  }
  return { converged, failures: failures + 1 };
}

/**
 * Covers exactly `h`, which failed as one step, in shorter ones: `attempt`
 * makes each and says whether it converged. What made the whole step fail is a
 * jump, and trapezoidal history must not carry across one, so each attempt
 * marks a discontinuity first (inert under backward Euler), and the step after
 * the last does too. `failures` leaves the whole step out.
 */
export function divideFailedStep(h: number, attempt: (h: number) => boolean): FixedStepResult {
  let failures = 0;
  let remaining = h;
  let subStep = h / 4;
  for (let i = 0; i < MAX_SUB_STEPS; i++) {
    const length = Math.min(remaining, Math.max(HOST_MIN_STEP_S, subStep));
    if (!attempt(length)) {
      failures += 1;
      if (isAtHostFloor(length)) break;
      subStep = length / 4;
      continue;
    }
    remaining -= length;
    // Rounding dust from the subtractions, not an interval to solve.
    if (remaining <= h * 1e-12) return { converged: true, failures };
    subStep = length * 2;
  }
  return { converged: false, failures };
}
