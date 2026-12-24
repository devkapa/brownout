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
 *   passed vacuously. The stand-in is the adapter with its AVR boards loaded
 *   past their start-up from reset (AVRLEAD, core option key 8), so every
 *   such case runs on the core; engine-alias.test.ts holds that no suite
 *   file reaches a classic engine through a test helper.
 * - `src/host/headless.ts` -> headless.ts beside the adapter: the host's
 *   default engine is classic.
 * - Anything else resolves as normal.
 *
 * The plugin applies to the suite files AND to every test-tree helper they
 * reach (import-graph.ts `suiteModules`), since a helper's own imports decide
 * which engine a case runs on. An engine a module under `src/` builds for
 * itself (spice/run.ts) is the code under test and is left alone.
 */

export const SIM_ENGINE = "src/sim/engine/sim-engine.ts";
export const ADAPTER = "test/core/suites/adapter.ts";
export const HEADLESS = "src/host/headless.ts";
export const CORE_HEADLESS = "test/core/suites/headless.ts";
export const AVR_RUNNING_ENGINE = "test/helpers/avr-running-engine.ts";
export const CORE_AVR_RUNNING_ENGINE = "test/core/suites/avr-running-engine.ts";

/** The module an allowlisted suite file's import should resolve to instead (repository-relative), or null to resolve it as normal. */
export function aliasTarget(_importer: string, resolved: string): string | null {
  if (resolved === SIM_ENGINE) return ADAPTER;
  if (resolved === AVR_RUNNING_ENGINE) return CORE_AVR_RUNNING_ENGINE;
  if (resolved === HEADLESS) return CORE_HEADLESS;
  return null;
}
