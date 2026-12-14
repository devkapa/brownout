/**
 * Which module answers an allowlisted suite file's import, for
 * vitest.core-suites.config.ts's resolver plugin: the decision as a pure
 * function of repository-relative paths, so engine-alias.test.ts can hold it
 * without running Vite.
 *
 * - `src/sim/engine/sim-engine.ts` (classic `SimEngine`) -> adapter.ts.
 * - `test/helpers/avr-running-engine.ts` -> the core stand-in beside the
 *   adapter (P0-IC). The helper builds its engine from its OWN import of
 *   sim-engine.js, which the plugin does not rewrite (its importer is the
 *   helper, not a suite file), so a case that built its engine through
 *   `avrRunningEngine()` ran on CLASSIC inside the core-suites project and
 *   passed vacuously. The stand-in is the adapter for a circuit with no AVR
 *   board and refuses one with a board: the core cannot start a board past
 *   its start-up from reset.
 * - Anything else resolves as normal.
 */

export const SIM_ENGINE = "src/sim/engine/sim-engine.ts";
export const ADAPTER = "test/core/suites/adapter.ts";
export const AVR_RUNNING_ENGINE = "test/helpers/avr-running-engine.ts";
export const CORE_AVR_RUNNING_ENGINE = "test/core/suites/avr-running-engine.ts";

/**
 * KNOWN HOLE, left open by P0-IC and reported: these files' "portable" cases
 * build an Arduino circuit through `avrRunningEngine()`, so they still run on
 * classic (13 cases in all; the coverage floor's only portable cases for
 * max7219, servo and ssd1306 are among them). Redirecting them makes all 13
 * throw the stand-in's start-up error. Closing it needs a core seed that
 * starts a board past its start-up, or those cases reclassified "not-yet": a
 * call for their owners, not P0-IC. Every other suite file gets the redirect,
 * so no new case falls through. engine-alias.test.ts fails if a file here
 * stops importing the helper, so the list cannot outlive the hole.
 */
export const AVR_RUNNING_ENGINE_ON_CLASSIC: ReadonlySet<string> = new Set([
  "test/sim/engine/arduino-bus.test.ts",
  "test/sim/engine/mcu-display-replay.test.ts",
  "test/sim/engine/mcu-servo-replay.test.ts",
  "test/sim/engine/servo-engine-physics.test.ts",
  "test/sim/engine/ssd1306-engine.test.ts",
  "test/sim/engine/wave8-max7219.test.ts",
]);

/** The module an allowlisted suite file's import should resolve to instead (repository-relative), or null to resolve it as normal. */
export function aliasTarget(importer: string, resolved: string): string | null {
  if (resolved === SIM_ENGINE) return ADAPTER;
  if (resolved === AVR_RUNNING_ENGINE) return AVR_RUNNING_ENGINE_ON_CLASSIC.has(importer) ? null : CORE_AVR_RUNNING_ENGINE;
  return null;
}
