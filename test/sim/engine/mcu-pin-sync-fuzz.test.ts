/**
 * Random programs that drive and read pins on counters, gates, comparators, RC lines and contacts, several groups at
 * once, read what the circuit gives when a step ends at every drive and every read (pin-read-programs.ts).
 * mcu-pin-sync-fuzz.slow.test.ts runs many more.
 */
import { describe, expect, it } from "vitest";
import { add, anyStep, emptyScore, PinReadCheck, randomProgram } from "./pin-read-programs.js";

const NONE_WRONG = { rc: 0, gate: 0, counter: 0, contacts: 0 };

describe("random programs on several groups of wiring", () => {
  for (const [boards, durationS, seeds] of [[1, 0.02, [3, 5, 6, 12, 13, 14, 20, 21, 26]], [2, 0.01, [1, 3, 4, 5, 6, 12]]] as const) {
    it(`read what the circuit gives, on ${boards} board${boards > 1 ? "s" : ""}, whatever the step`, () => {
      const [total, unsynced] = [emptyScore(), emptyScore()];
      for (const seed of seeds) {
        const check = new PinReadCheck(randomProgram(seed, durationS, boards));
        for (const h of [1e-3, 1e-4, anyStep(seed)]) {
          const score = check.run(h);
          expect.soft([seed, score.wrong, score.falseEdges]).toEqual([seed, NONE_WRONG, 0]);
          add(total, score);
          add(unsynced, check.run(h, false));
        }
        // An editor loads the circuit again whenever a part is touched, and the boards run on.
        const score = check.run(1e-4, true, 3);
        expect.soft(["reloaded", seed, score.wrong, score.falseEdges, score.capped]).toEqual(["reloaded", seed, NONE_WRONG, 0, 0]);
      }
      for (const reads of Object.values(total.reads)) expect(reads).toBeGreaterThan(0);
      // The same reads from the levels each step begins with, so that the check is known to tell.
      for (const wrong of Object.values(unsynced.wrong)) expect(wrong).toBeGreaterThan(0);
      // None of these asks for more solves than a board may have.
      expect(total.capped).toBe(0);
      // Where there is no start to go back to, it does no worse than that.
      expect(total.first).toBeGreaterThan(0);
      expect(total.firstWrong).toBeLessThanOrEqual(unsynced.firstWrong);
    }, 60_000);
  }
});
