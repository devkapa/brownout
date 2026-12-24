/**
 * The shortest step a host takes, and which failed step is its last: one
 * answer for the hosts, which stop there, and for the engine, which only then
 * tries the solutions a shorter step would have made unnecessary. When the two
 * disagreed, a step a hair above 10 ns stopped the clock on a circuit the
 * engine would have rescued at 10 ns.
 */

/** Seconds. */
export const HOST_MIN_STEP_S = 1e-8;

/**
 * Whether a step of h is at the hosts' floor: if it fails there is no shorter
 * one worth trying. The margin is for a controller that quarters a failed
 * step, which can end a hair above the minimum.
 */
export function isAtHostFloor(h: number): boolean {
  return h <= HOST_MIN_STEP_S * 1.01;
}
