import { SimEngine } from "../../src/sim/engine/sim-engine.js";

/**
 * EDGEIC5 test seed: a classic engine whose Arduino boards are already past the ATmega328P's start-up from reset
 * (AVR_START_UP_S, 66.02 ms) after every load, so a sketch runs from the load as it did before the delay existed.
 * For tests about something else (event replay, bus order, displays, servos): the start-up itself is pinned by
 * test/sim/engine/arduino.test.ts and core/src/mcu/avr/kernel_tests.rs. Test-only: it clears the engine's private
 * start-up hold and puts each board's boot time back at the load.
 */
export function avrRunningEngine(): SimEngine {
  const engine = new SimEngine();
  const load = engine.load.bind(engine);
  engine.load = (...args: Parameters<SimEngine["load"]>): ReturnType<SimEngine["load"]> => {
    const out = load(...args);
    const e = engine as unknown as { _avrStartHold: Map<string, number>; _mcuBootSimTime: Map<string, number>; simTime: number };
    for (const id of e._avrStartHold.keys()) e._mcuBootSimTime.set(id, e.simTime);
    e._avrStartHold.clear();
    return out;
  };
  return engine;
}
