/**
 * A 74LS161 on an Uno's 5 V pin with a decoupling capacitor across it counts the board's clock pulses.
 *
 * DECAP1: the capacitor starts at 0 V, so at the load the board's own supply reads 0 V and crosses its 3 V window
 * microseconds later. On the core the board took that for an outage and waited out the ATmega328P's 66 ms start-up
 * from reset, which the test seed (avrRunningEngine(), a board past its start-up at the load) exists to skip; every
 * pulse then came after the run, and the counter held 0 where it holds 203 mod 16. The same count as
 * mcu-slow-clock-once.test.ts's "costs no more solves on the board, with a decoupling capacitor", whose solve-count
 * assertion is classic's own, so that case cannot run on the core.
 */
import { avrRunningEngine } from "../../helpers/avr-running-engine.js";
import { describe, expect, it } from "vitest";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { counter, duration, edge, held, pulses, unoCircuit, wire } from "./uno-chips.js";

// Long enough after the board starts for its program to be left alone.
const edges = [...Array.from({ length: 11 }, () => edge(3, 0, 10000)), ...pulses(0, 203, 50)];
const chips = [counter("u", { "/load": "1" })];

function decoupled(capacitance: number): SimCircuit {
  const { components, wires } = unoCircuit(chips, edges);
  components.push({ id: "decoupling", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance } });
  wires.push(wire("uno", "5v", "decoupling", "a"), wire("uno", "gnd", "decoupling", "b"));
  return { components, wires };
}

describe("a chip on the board's 5 V with a decoupling capacitor", () => {
  for (const [name, capacitance] of [["100 nF", 100e-9], ["10 uF", 10e-6]] as const) {
    it(`counts every pulse with ${name} across the supply`, () => {
      const engine = avrRunningEngine();
      engine.load(decoupled(capacitance));
      for (let i = 0, steps = Math.ceil(duration(edges) / 1e-3) + 2; i < steps; i++) engine.step(1e-3);
      expect(held(engine, chips)).toMatchObject({ u: { count: 203 % 16 } });
    });
  }
});
