/**
 * Gate 1's stand-in for test/helpers/avr-running-engine.ts, aliased in by
 * vitest.core-suites.config.ts's resolver plugin for every suite file's own
 * import of that helper (engine-alias.ts).
 *
 * The classic helper builds a classic `SimEngine` from its own import of
 * sim-engine.js, which the plugin does not rewrite (its importer is the
 * helper, not a suite file). Before P0-IC every case that built its engine
 * through `avrRunningEngine()` therefore ran on CLASSIC inside the
 * core-suites project: a vacuous pass of exactly the kind adapter.ts's
 * no-silent-fallback check exists to refuse.
 *
 * The classic helper does one thing beyond `new SimEngine()`: after each load
 * it clears every AVR board's start-up from reset (EDGEIC5, AVR_START_UP_S),
 * so a sketch runs from the load. AVRLEAD gave the core the same seed (core
 * option key 8 `AVR_RUNNING`, through CoreEngine and HeadlessRunner's
 * `avrRunning`): every board a load powers up has its cycle 0 at the load.
 * A reset still waits the start-up out, as on classic (the helper wraps
 * load() only).
 */
import { SimEngine } from "./adapter.js";
import { HeadlessRunner } from "./headless.js";
import type { HeadlessRunnerOptions } from "../../../src/host/headless.js";

export function avrRunningEngine(): SimEngine {
  return new SimEngine({ avrRunning: true });
}

/**
 * The stand-in for classic's `passAvrStartUp(engine)`, which clears each board's start-up hold right after a load
 * of an engine it did not build. The core's seed is load-time only (option key 8, rejected after the load), so
 * this cannot clear a hold after the fact: for an engine whose loads already carry the seed (avrRunningEngine()
 * above) it has nothing left to do, as classic's has nothing left after its own wrapped load; for any other it
 * throws rather than let a case run with the board still in its start-up.
 */
export function passAvrStartUp(engine: SimEngine): void {
  if (engine instanceof SimEngine && engine.avrRunning) return;
  throw new Error("passAvrStartUp: the core seeds a board's start-up at the load only (option key 8); build the engine with avrRunningEngine() or HeadlessRunner({ avrRunning: true })");
}

/**
 * The stand-in for classic's avrRunningRunner() (UNJUDGED1): the runner's loads carry the core's start-up seed
 * (HeadlessRunner `avrRunning`, option key 8), the counterpart of classic's hold cleared after each load. The
 * stand-in runner then runs on the core (avrRunning needs engine "core"), and a fallback throws.
 */
export function avrRunningRunner(options?: HeadlessRunnerOptions): HeadlessRunner {
  return new HeadlessRunner({ ...options, avrRunning: true });
}
