/** LinearSystem.determinantSign() on both backends, against cofactor expansion. */
import { describe, expect, it } from "vitest";
import { MNA } from "../../../src/sim/engine/mna.js";
import { SparseMNA } from "../../../src/sim/engine/sparse-mna.js";

function determinant(m: number[][]): number {
  if (m.length === 1) return m[0]![0]!;
  return m[0]!.reduce((sum, value, col) => {
    if (value === 0) return sum;
    const minor = m.slice(1).map((row) => row.filter((_, c) => c !== col));
    return sum + (col % 2 ? -1 : 1) * value * determinant(minor);
  }, 0);
}

describe.each([
  ["dense", (n: number) => new MNA(n)],
  ["sparse", (n: number) => new SparseMNA(n)],
] as const)("determinantSign: %s", (_name, create) => {
  it("matches the determinant of random sparse matrices, refactorized values included", () => {
    let seed = 7;
    const random = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
    const seen = new Set<number>();
    for (let trial = 0; trial < 200; trial++) {
      const n = 1 + Math.floor(random() * 6);
      const system = create(n);
      const pattern = Array.from({ length: n }, (_, r) => Array.from({ length: n }, (_, c) => r === c || random() < 0.4));
      for (let pass = 0; pass < 3; pass++) {
        const m = pattern.map((row) => row.map((used) => (used ? (random() - 0.5) * 10 ** (random() * 6 - 3) : 0)));
        // A zero diagonal, as an ideal source's branch row has.
        if (n > 1 && trial % 2) m[n - 1]![n - 1] = 0;
        const det = determinant(m);
        system.clear();
        m.forEach((row, r) => row.forEach((value, c) => { if (value !== 0) system.add(r, c, value); }));
        system.solve();
        const sign = system.determinantSign();
        if (system.lastSolveInfo.singular) expect(sign).toBe(0);
        else expect(sign).toBe(Math.sign(det));
        seen.add(sign);
      }
    }
    expect(seen.has(1) && seen.has(-1)).toBe(true);
  });

  it("is 0 before a solve and for a singular matrix", () => {
    const system = create(2);
    expect(system.determinantSign()).toBe(0);
    for (const [r, c] of [[0, 0], [0, 1], [1, 0], [1, 1]] as const) system.add(r, c, 1);
    system.solve();
    expect(system.determinantSign()).toBe(0);
  });
});
