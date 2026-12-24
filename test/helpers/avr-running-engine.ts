import { SimEngine } from "../../src/sim/engine/sim-engine.js";
import { HeadlessRunner, type HeadlessRunnerOptions } from "../../src/host/headless.js";

/**
 * EDGEIC5 test seed: a classic engine whose Arduino boards are already past the ATmega328P's start-up from reset
 * (AVR_START_UP_S, 66.02 ms) after every load, so a sketch runs from the load as it did before the delay existed.
 * For tests about something else (event replay, bus order, displays, servos): the start-up itself is pinned by
 * test/sim/engine/arduino.test.ts and core/src/mcu/avr/kernel_tests.rs. Test-only: it clears each board's private
 * start-up hold and puts each board's boot time back at the load.
 */
export function avrRunningEngine(): SimEngine {
  const engine = new SimEngine();
  const load = engine.load.bind(engine);
  engine.load = (...args: Parameters<SimEngine["load"]>): ReturnType<SimEngine["load"]> => {
    const out = load(...args);
    passAvrStartUp(engine);
    return out;
  };
  return engine;
}

/**
 * The same seed for an engine a test does not construct (HeadlessRunner's): call it right after the load, and the
 * boards that load booted run from it.
 */
export function passAvrStartUp(engine: SimEngine): void {
  // EDGEIC5c: each board holds its own whole start-up cycles (ArduinoMcu holdStartUp); a board this load booted
  // still has them all.
  type Held = { _startUpCycles?: number; holdStartUp?(cycles: number): void };
  const e = engine as unknown as { state: { arduinos: Map<string, Held> }; _mcuBootSimTime: Map<string, number>; simTime: number };
  for (const [id, mcu] of e.state.arduinos) {
    if (!mcu._startUpCycles) continue;
    e._mcuBootSimTime.set(id, e.simTime);
    mcu.holdStartUp?.(0);
  }
}

/**
 * UNJUDGED1: the same seed for a host run, as one constructor, so the core-suites stand-in can answer it with the
 * core's load-time seed (HeadlessRunner `avrRunning`, option key 8) instead of a hold cleared after the fact, which
 * the core cannot do. Every load of the runner clears the start-up of the boards that load booted, as
 * avrRunningEngine() does for an engine.
 */
export function avrRunningRunner(options?: HeadlessRunnerOptions): HeadlessRunner {
  const runner = new HeadlessRunner(options);
  const load = runner.load.bind(runner);
  runner.load = (...args: Parameters<HeadlessRunner["load"]>): ReturnType<HeadlessRunner["load"]> => {
    const out = load(...args);
    passAvrStartUp(runner.engine);
    return out;
  };
  return runner;
}
