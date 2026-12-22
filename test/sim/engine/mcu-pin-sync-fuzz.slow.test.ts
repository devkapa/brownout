/**
 * The random programs of mcu-pin-sync-fuzz.test.ts, more of them and longer. PIN_FUZZ_SEED moves on to others than the
 * gate's, and PIN_FUZZ_PROGRAMS sets how many of each kind.
 */
import { describe, expect, it } from "vitest";
import { add, anyStep, emptyScore, PinReadCheck, randomProgram } from "./pin-read-programs.js";

const NONE_WRONG = { rc: 0, gate: 0, counter: 0, contacts: 0 };
const FIRST = Number(process.env.PIN_FUZZ_SEED ?? 1000);
/** The most of a program's reads that may fall in steps which took all their solves, and so are not held to the circuit. */
const CAPPED_SHARE = 0.02;
const PROGRAMS = Number(process.env.PIN_FUZZ_PROGRAMS ?? 40);

describe("many random programs on several groups of wiring", () => {
  // Half of them start past 100 ms, when a board's steps can be taken back only once it has touched wiring that remembers.
  for (const [name, boards, durationS, clocks] of [
    ["short", 1, 0.04, false], ["long", 1, 0.15, false], ["two-board", 2, 0.03, false], ["clocked", 1, 0.04, true], ["two-board clocked", 2, 0.03, true],
  ] as const) {
    it(`read what the circuit gives, ${PROGRAMS} ${name} ones`, () => {
      const [total, unsynced] = [emptyScore(), emptyScore()];
      for (let seed = FIRST; seed < FIRST + PROGRAMS; seed++) {
        const check = new PinReadCheck(randomProgram(seed, durationS, boards, clocks));
        const own = emptyScore();
        for (const h of [1e-3, 1e-4, 2e-5, anyStep(seed)]) {
          const score = check.run(h);
          expect.soft([seed, score.wrong, score.falseEdges, score.miscounted]).toEqual([seed, NONE_WRONG, 0, 0]);
          add(own, score);
          add(total, score);
          add(unsynced, check.run(h, false));
        }
        for (const every of [1, 7]) {
          const score = check.run(1e-4, true, every);
          expect.soft([`reloaded every ${every}`, seed, score.wrong, score.falseEdges, score.miscounted]).toEqual([`reloaded every ${every}`, seed, NONE_WRONG, 0, 0]);
          add(own, score);
        }
        const reads = Object.values(own.reads).reduce((sum, n) => sum + n, own.capped);
        expect.soft([seed, own.capped], `${own.cappedWrong} of them wrong, of ${reads} reads`).toEqual([seed, Math.min(own.capped, Math.floor(reads * CAPPED_SHARE))]);
      }
      expect(total.firstWrong).toBeLessThanOrEqual(unsynced.firstWrong);
      console.log(name, JSON.stringify({ synced: total, unsynced }));
    }, 1_800_000);
  }
});
