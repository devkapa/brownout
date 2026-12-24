/**
 * On the core, a chip clocked by another chip sees that edge the upstream
 * part's datasheet delay after the board's write: a write the board makes
 * inside that window reaches the chained chip first. CD4017 clock to decoded
 * out at 5 V is 325 ns typical, 650 ns maximum (TI SCHS027C).
 *
 * This is seed 40 of the random chains in
 * test/sim/engine/mcu-chain-clock-once.test.ts, cut down: the CD4017's Q5
 * clocks a 74LS161's parallel load whose B input is a board pin. Classic
 * loads 1 on B either way; the core's answer depends on when B falls.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { counter, duration, edge, pulses, unoCircuit, type Chip, type Edge } from "../sim/engine/uno-chips.js";
import { SimEngine } from "./suites/adapter.js";

const chips: Chip[] = [
  { id: "c0", kind: "cd4017", in: { clk: "p0" } },
  counter("c1", { clk: "c0.q5", "/load": "0", b: "p2" }),
];

/** What the 74LS161 loaded after the CD4017's fifth clock, when `fifth` is followed by B (p2) falling. */
function loaded(fifth: Edge[]): number | undefined {
  const edges = [edge(2, 1, 3), ...pulses(0, 4, 3), ...fifth, edge(2, 0, 3)];
  const engine = new SimEngine({ avrRunning: true });
  engine.load(unoCircuit(chips, edges));
  for (let t = 0; t < duration(edges) + 100e-6; t += 13e-6) engine.step(13e-6);
  return engine.getIcState("c1")?.count;
}

describe("seed 40: a CD4017's Q5 clocks a 74LS161 parallel load, B from the board", () => {
  beforeAll(async () => {
    await initCore();
  });

  it("loads 0 when B falls 250 ns after the write that clocks the CD4017, before Q5 has risen", () => {
    // Each sbi/cbi is 125 ns at 16 MHz; the write to the unused p3 puts B's fall 250 ns after p0's rise.
    expect(loaded([edge(0, 1), edge(3, 1)])).toBe(0);
  });

  it("loads 2 when B falls 1 us after that write", () => {
    expect(loaded([edge(0, 1, 1)])).toBe(2);
  });
});
