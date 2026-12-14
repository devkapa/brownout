/**
 * Gate 1's stand-in for test/helpers/avr-running-engine.ts, aliased in by
 * vitest.core-suites.config.ts's resolver plugin for an allowlisted suite
 * file's own import of that helper.
 *
 * The classic helper builds a classic `SimEngine` from its own import of
 * sim-engine.js. The plugin only rewrites imports whose immediate importer is
 * a suite file, so before this stand-in existed every case that built its
 * engine through `avrRunningEngine()` ran on CLASSIC inside the core-suites
 * project: a vacuous pass of exactly the kind adapter.ts's no-silent-fallback
 * check exists to refuse (P0-IC found it on hc595-qh2-daisy-chain).
 *
 * The classic helper does one thing beyond `new SimEngine()`: after each load
 * it clears every AVR board's start-up from reset (EDGEIC5, AVR_START_UP_S),
 * so a sketch runs from the load. The core has no such test seed: a board it
 * loads always waits out its start-up (core/src/mcu/avr/host.rs, BoardHost
 * `lead`). So this stand-in returns the core adapter unchanged for a circuit
 * with no AVR board, where the helper is plain `new SimEngine()`, and throws
 * for a circuit with one rather than run it with a start-up the case does not
 * expect.
 */
import { isArduinoBoardKind } from "../../../src/circuit/arduino.js";
import { SimEngine, type SimCircuit } from "./adapter.js";

/** Thrown by the stand-in's load() for a circuit with an AVR board: the core cannot skip the board's start-up. */
export class CoreSuiteNoStartUpSkipError extends Error {
  constructor(boards: readonly string[]) {
    super(
      `core-suites avrRunningEngine: ${boards.join(", ")} would need its start-up from reset skipped, ` +
        "and the core has no seed for that (every board it loads waits out AVR_START_UP_S). Classify the case " +
        "\"not-yet\" until the core can start a board past its start-up, or build the engine with `new SimEngine()` " +
        "and step past AVR_START_UP_S.",
    );
    this.name = "CoreSuiteNoStartUpSkipError";
  }
}

export function avrRunningEngine(): SimEngine {
  const engine = new SimEngine();
  const load = engine.load.bind(engine);
  engine.load = (circuit: SimCircuit): void => {
    const boards = circuit.components.filter((c) => isArduinoBoardKind(c.kind)).map((c) => c.id);
    if (boards.length > 0) throw new CoreSuiteNoStartUpSkipError(boards);
    load(circuit);
  };
  return engine;
}
