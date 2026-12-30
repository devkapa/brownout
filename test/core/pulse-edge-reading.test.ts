/**
 * RL61 (release blocker 63): a reading taken at a pulse edge's own instant reads the edge's corner, not one float
 * step into its ramp. Board 61 (w1g battery rail sag returns): a cell (OCV = 5 SoC, 1 Ah, R = 1 ohm) feeds the load
 * `rl` (4 ohm) into a pulse source `ld` (5 V, to 0 V for 3 ms every 10 ms from 10 ms, 1 ns ramps). Between pulses
 * `rl` carries only the cell's recharge, (OCV - 5) / 5, a few uA, so a 1 ns ramp entered by one float step at
 * t = 0.1 s (1.4e-17 s, 69 nV on `ld`) moves `rl` by 17 nA, 2-3 A0. The engine scheduled edge c at
 * `td + c*per` rounded twice (0.01 + 6*0.01 = 0.06999999999999999), one step before the host's reading at
 * 70 * 0.001 = 0.07, where the edge really is.
 *
 * Reference (closed form, engine-independent): with u = 5 - v(t) piecewise linear, x = 1 - SoC obeys
 * x' = c u - k x, c = 1 / ((R + 4) 3600), k = 5c, integrated exactly per segment (x E + c (u0 phi1 + mu phi2),
 * E = exp(-k h)); then i(rl) = (5 SoC - v(t)) / (R + 4) at each reading, v(t) the pulse's value at the decimal
 * reading instant (a reading at an edge's instant is the corner, v = 5). The 74LS04's supply draw (about 2e-11 A
 * from the cell's node) is under 1e-3 A0 and left out. The same closed form at full precision (rational arithmetic,
 * ship-logs/rl61/closedform.py) gives -4.999955139e-6 A at 0.07 s and -7.499901459e-6 A at 0.1 s.
 * Readings are the identity tool's frames (k * frameS, the last one the run's end), 60 Hz and 1 ms, as the gate.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";

const FIXTURE = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../fixtures/core/61-w1g-battery-rail-sag-returns.sim.json");
const [V1, TD, PER, PW, TR, TF, CAP_S] = [5, 0.01, 0.01, 0.003, 1e-9, 1e-9, 3600];
const resistance = (soc: number) => 1 + (0.5 * (1 - soc) ** 2) / (soc + 0.05);

/** One segment of length h with u = 5 - v going from u0 at slope mu, from x = 1 - SoC. */
function step(x: number, u0: number, mu: number, h: number): number {
  if (h <= 0) return x;
  const c = 1 / ((resistance(1 - x) + 4) * CAP_S), k = 5 * c, kh = k * h;
  const phi1 = -Math.expm1(-kh) / k;
  const phi2 = h * h * (1 / 2 - kh / 6 + (kh * kh) / 24 - (kh * kh * kh) / 120);
  return x * Math.exp(-kh) + c * (u0 * phi1 + mu * phi2);
}

/** The cycle's segments in u = 5 - v: rise (u 0 -> 5), low (u = 5), fall (u 5 -> 0), high (u = 0). */
const CYCLE: [number, number, number][] = [[TR, 0, V1 / TR], [PW, V1, 0], [TF, V1, -V1 / TF], [PER - TR - PW - TF, 0, 0]];

/** i(rl) at `cycles` whole cycles after td plus `into` seconds (into in [0, per)), or `before` seconds of the first td. */
function rlAt(cycles: number, into: number): number {
  let x = 0;
  x = step(x, 0, 0, TD);
  for (let n = 0; n < cycles; n++) for (const [h, u0, mu] of CYCLE) x = step(x, u0, mu, h);
  let left = into, u = 0;
  for (const [h, u0, mu] of CYCLE) {
    const take = Math.min(left, h);
    x = step(x, u0, mu, take);
    u = u0 + mu * take;
    left -= take;
    if (left <= 0) break;
  }
  const soc = 1 - x;
  return (V1 * soc - (V1 - u)) / (resistance(soc) + 4);
}

/** The reading at `num / den` s (an exact decimal instant), placed against the schedule in integers of 1/3000 s. */
function reference(num: number, den: number): number {
  const units = (num * 3000) / den; // 60 Hz and 1 ms readings are whole units
  if (!Number.isInteger(units)) throw new Error(`reading ${num}/${den} is not on the 1/3000 s grid`);
  const tdU = 30, perU = 30;
  if (units <= tdU) return rlBeforeTd(units / 3000);
  const cycles = Math.floor((units - tdU) / perU), into = (units - tdU - cycles * perU) / 3000;
  return rlAt(cycles, into);
}
function rlBeforeTd(t: number): number {
  const x = step(0, 0, 0, t), soc = 1 - x;
  return (V1 * soc - V1) / (resistance(soc) + 4);
}

const A0 = (i: number) => 1e-9 + 1e-3 * Math.abs(i);
const OPTIONS: Record<string, object> = {
  default: {},
  noSolutionCache: { noSolutionCache: true },
  forceStepped: { forceStepped: true },
  integrationTrap: { integrationMethod: "trap" },
  exact: { noSolutionCache: true, noRailShortcut: true, integrationMethod: "trap" },
};
// The identity tool's frames: k * frameS, the last one replaced by the run's end (0.1 s); the decimal instant of each.
const FRAMES: Record<string, { t: number; num: number; den: number }[]> = {
  "60Hz": [1, 2, 3, 4, 5].map((k) => ({ t: k * (1 / 60), num: k, den: 60 })).concat([{ t: 0.1, num: 1, den: 10 }]),
  "1ms": Array.from({ length: 100 }, (_, i) => (i === 99 ? { t: 0.1, num: 1, den: 10 } : { t: (i + 1) * 0.001, num: i + 1, den: 1000 })),
};

beforeAll(async () => {
  await initCore();
});

describe("a reading at a pulse edge's instant reads the corner (RL61, board 61)", () => {
  it("the closed form matches its rational-arithmetic check at the two edges the engine missed", () => {
    expect(Math.abs(reference(7, 100) - -4.999955139133e-6)).toBeLessThan(1e-14);
    expect(Math.abs(reference(1, 10) - -7.499901459124e-6)).toBeLessThan(1e-14);
  });
  for (const [frames, readings] of Object.entries(FRAMES)) {
    for (const [name, options] of Object.entries(OPTIONS)) {
      it(`rl and ld within A0 of the closed form at every ${frames} reading (${name})`, () => {
        const circuit = JSON.parse(fs.readFileSync(FIXTURE, "utf8")) as SimCircuit;
        const e = new CoreEngine();
        e.load(circuit, CORE_IMPLEMENTED_KINDS, options);
        const off: string[] = [];
        for (const r of readings) {
          e.advance(r.t);
          const want = reference(r.num, r.den), el = e.getElementI();
          for (const [id, got] of [["rl", el.rl!], ["ld", el.ld!]] as const) {
            const share = Math.abs(got - want) / A0(want);
            if (!(share <= 1)) off.push(`${id} @${r.t}: ${got.toExponential(9)} vs ${want.toExponential(9)} (${share.toFixed(3)} A0)`);
          }
        }
        expect(off, off.join("\n")).toEqual([]);
      });
    }
  }
});
