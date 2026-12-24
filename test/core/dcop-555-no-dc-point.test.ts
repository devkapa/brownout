/**
 * W6-A2e: the NE555 astable's DC operating point, an R172 exception and an
 * R174-style divergence row.
 *
 * An astable has no DC point. With its timing capacitor open the 555's
 * latch chases itself at the instant: on the core the DC program's load is a
 * delta livelock whose cycle the 555's own flip-flop owns (held still, the
 * rest of the board settles). Neither engine returns a DC point, so no row
 * here or anywhere compares the 555's OP voltages between the engines:
 * - the core stops its ladder at stage a, as classic's capped regime settle
 *   does (method "direct", regimeIterations at the cap), and its point is the
 *   transient's own state at t (SPICE's UIC start), with the live state and
 *   the clock untouched. It is judged against that state, exactly;
 * - classic's capped regime settle returns the caps-open picture in whichever
 *   phase the parity of its regime cap leaves, moving the state by up to
 *   5 V: its own OP at caps 7 and 8 differs by about 5 V on the timing node.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine as Classic } from "../../src/sim/engine/sim-engine.js";
import { breadboardToSimCircuit } from "../helpers/circuit/breadboard.js";
import { chaser555CounterCircuit } from "../helpers/embedded-fixtures.js";
import { SimEngine as CoreSim } from "./suites/adapter.js";

const w0v = (v: number): number => 100e-6 + 1e-3 * Math.abs(v);
const CAP = 8; // classic's default outer regime cap, the core's too

beforeAll(async () => {
  await initCore();
});

describe("W6-A2e: the 555 astable has no DC point (R172 exception)", () => {
  for (const steps of [0, 25]) {
    it(`the core's OP is its own transient state at t, exactly (${String(steps)} ms)`, () => {
      const core = new CoreSim();
      core.load(breadboardToSimCircuit(chaser555CounterCircuit));
      for (let s = 0; s < steps; s++) core.step(1e-3);
      const t = core.simTime;
      const before = { ...core.getNetV() };
      const op = core.dcOperatingPoint();
      expect(op.converged).toBe(true);
      expect(op.method).toBe("direct");
      expect(op.regimeIterations).toBe(CAP);
      expect(op.iterations).toBeGreaterThanOrEqual(op.regimeIterations);
      expect(Object.is(core.simTime, t), "the clock is kept").toBe(true);
      const after = core.getNetV();
      const nets = Object.keys(before);
      expect(nets.length).toBeGreaterThan(0);
      expect(Object.keys(op.netV).sort()).toEqual([...nets].sort());
      for (const k of nets) {
        expect(Object.is(op.netV[k], before[k]), `${k}: the point is the state at t`).toBe(true);
        expect(Object.is(after[k], before[k]), `${k}: the live state is as it was`).toBe(true);
      }
    });

    it(`classic's OP is no DC point either: it flips with its regime cap's parity (${String(steps)} ms, divergence row)`, () => {
      const points = [CAP - 1, CAP].map((cap) => {
        const classic = new Classic();
        classic.load(breadboardToSimCircuit(chaser555CounterCircuit));
        for (let s = 0; s < steps; s++) classic.step(1e-3);
        const before = { ...classic.getNetV() };
        const op = classic.dcOperatingPoint({ maxOuterRegimeIters: cap });
        expect(op.converged).toBe(true);
        expect(op.method).toBe("direct");
        expect(op.regimeIterations).toBe(cap);
        const moved = Math.max(...Object.keys(before).map((k) => Math.abs((op.netV[k] ?? Number.NaN) - before[k]) / w0v(before[k])));
        expect(moved, "classic moves the state it was given").toBeGreaterThan(1);
        return op.netV;
      });
      const [odd, even] = points;
      const flip = Math.max(...Object.keys(even).map((k) => Math.abs((odd[k] ?? Number.NaN) - even[k]) / w0v(even[k])));
      expect(flip, "caps 7 and 8 land on different phases").toBeGreaterThan(1000);
    });
  }
});
