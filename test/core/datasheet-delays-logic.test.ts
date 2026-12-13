/**
 * R167 phase 2 (DLY2): the logic families switch at their datasheet delays
 * (src/parts/datasheet-delays.ts) in the CORE; classic keeps its own timing
 * (74LS package delay from the step end) and is not benched here.
 *
 * Each bench drives one input with a 200 ns pulse (1 ns edges) and measures
 * the output's 2.5 V crossings from the input's: both directions within 1 ns
 * of the table. Then: a pulse shorter than tpd is filtered (inertial), and a
 * 74HC74 ripple chain (Q1 clocks the second flip-flop) shows the summed
 * CLK->Q delays. The core is advanced on a 0.25 ns grid, so an event inside
 * a host step is read at its own time.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CORE_IC_DELAY_PAIRS } from "../../src/core/kinds.js";
import { resolveDelayTail } from "../../src/core/compile/delays.js";
import { specsForComponent, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { datasheetPairS } from "../../src/parts/datasheet-delays.js";
import { hi, lo, power, pulse, src, vcc, wire } from "../helpers/dly1-circuits.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const TD = 1e-6;
const GRID = 0.25e-9;
const NS = 1e-9;
const PW = 200 * NS;

const PINS: Readonly<Record<string, readonly string[]>> = {
  "74ls00": ["1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3a", "3b", "4y", "4a", "4b", "vcc"],
  "74ls04": ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"],
  "74ls08": ["1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3a", "3b", "4y", "4a", "4b", "vcc"],
  "74ls32": ["1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3a", "3b", "4y", "4a", "4b", "vcc"],
  "74ls86": ["1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3a", "3b", "4y", "4a", "4b", "vcc"],
  "74ls153": ["/1g", "b", "1c3", "1c2", "1c1", "1c0", "1y", "gnd", "2y", "2c0", "2c1", "2c2", "2c3", "a", "/2g", "vcc"],
  "74ls283": ["s2", "b2", "a2", "s1", "a1", "b1", "c0", "gnd", "c4", "s4", "b4", "a4", "s3", "a3", "b3", "vcc"],
  "74hc14": ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"],
  "74hc138": ["a0", "a1", "a2", "e1n", "e2n", "e3", "y7n", "gnd", "y6n", "y5n", "y4n", "y3n", "y2n", "y1n", "y0n", "vcc"],
  "74ls47": ["b", "c", "lt_n", "rbo_n", "rbi_n", "d", "a", "gnd", "e_out", "d_out", "c_out", "b_out", "a_out", "g_out", "f_out", "vcc"],
  "74hc74": ["clr1_n", "d1", "clk1", "pre1_n", "q1", "q1_n", "gnd", "q2_n", "q2", "pre2_n", "clk2", "d2", "clr2_n", "vcc"],
};
const part = (id: string, kind: string): Component => ({ id, kind, pins: PINS[kind]!.map((p) => ({ id: p })), params: {} });

/** Times (s, from TD) at which each watched pin's net crosses 2.5 V, in order (as datasheet-delays.test.ts). */
function crossings(circuit: SimCircuit, pins: readonly string[], windowS: number): Record<string, number[]> {
  const out: Record<string, number[]> = Object.fromEntries(pins.map((p) => [p, []]));
  let last: boolean[] | undefined;
  const core = new CoreEngine();
  try {
    core.load(circuit);
    const nets = pins.map((p) => core.getNetIdForPin(p.split("/")[0]!, p.split("/")[1]!)!);
    core.advance(TD - 10 * NS);
    for (let k = 1, n = Math.round((windowS + 10 * NS) / GRID); k <= n; k++) {
      const t = TD - 10 * NS + k * GRID;
      core.advance(t);
      const netV = core.getNetV();
      const now = nets.map((id) => (netV[id] ?? 0) > 2.5);
      if (last) now.forEach((v, i) => v !== last![i] && out[pins[i]!]!.push(t - TD));
      last = now;
    }
  } finally {
    core.dispose();
  }
  return out;
}

const ns = (kind: string, pair: string): readonly [number, number] => {
  const p = datasheetPairS(kind, pair);
  if (!p) throw new Error(`no table figure for ${kind} ${pair}`);
  return [p[0] / NS, p[1] / NS];
};

interface Bench {
  name: string;
  kind: string;
  /** The pulsed input pin. */
  edge: string;
  out: string;
  /** Static input levels. */
  high?: string[];
  low?: string[];
  /** Expected delay (ns) of the output move caused by the input's rise, then by its fall (undefined: not measured). */
  rise: number | undefined;
  fall: number | undefined;
  pullUp?: boolean;
}

const [d00h, d00l] = ns("74ls00", "data");
const [d04h, d04l] = ns("74ls04", "data");
const [d08h, d08l] = ns("74ls08", "data");
const [d32h, d32l] = ns("74ls32", "data");
const [d86h, d86l] = ns("74ls86", "data");
const [d86hh, d86hl] = ns("74ls86", "dataOtherHigh");
const [sumH, sumL] = ns("74ls283", "sum");
const [carH, carL] = ns("74ls283", "carry");
const [d14h, d14l] = ns("74hc14", "data");
const [d138h, d138l] = ns("74hc138", "data");
const [, d47l] = ns("74ls47", "data");
const [d153h, d153l] = ns("74ls153", "data");
const [s153h, s153l] = ns("74ls153", "select");

// `rise`/`fall` name the INPUT edge; the figure is the output's direction's (an inverting path takes tPHL on the rise).
const BENCHES: Bench[] = [
  { name: "74LS00 A->Y", kind: "74ls00", edge: "1a", out: "1y", high: ["1b"], rise: d00l, fall: d00h },
  { name: "74LS04 A->Y", kind: "74ls04", edge: "1a", out: "1y", rise: d04l, fall: d04h },
  { name: "74LS08 A->Y", kind: "74ls08", edge: "1a", out: "1y", high: ["1b"], rise: d08h, fall: d08l },
  { name: "74LS32 A->Y", kind: "74ls32", edge: "1a", out: "1y", low: ["1b"], rise: d32h, fall: d32l },
  { name: "74LS86 A->Y, other input LOW", kind: "74ls86", edge: "1a", out: "1y", low: ["1b"], rise: d86h, fall: d86l },
  { name: "74LS86 A->Y, other input HIGH", kind: "74ls86", edge: "1a", out: "1y", high: ["1b"], rise: d86hl, fall: d86hh },
  { name: "74LS283 A1->S1", kind: "74ls283", edge: "a1", out: "s1", low: ["b1", "a2", "b2", "a3", "b3", "a4", "b4", "c0"], rise: sumH, fall: sumL },
  { name: "74LS283 A4->C4", kind: "74ls283", edge: "a4", out: "c4", high: ["b4"], low: ["a1", "b1", "a2", "b2", "a3", "b3", "c0"], rise: carH, fall: carL },
  { name: "74HC14 A->Y", kind: "74hc14", edge: "1a", out: "1y", rise: d14l, fall: d14h },
  { name: "74HC138 A0->Y1", kind: "74hc138", edge: "a0", out: "y1n", high: ["e3"], low: ["a1", "a2", "e1n", "e2n"], rise: d138l, fall: d138h },
  // Open collector: the release (rise) is the pull-up's, so only the sink (A falling: 1 -> 0 lights segment a) is timed.
  { name: "74LS47 A->a (sink)", kind: "74ls47", edge: "a", out: "a_out", high: ["lt_n", "rbo_n", "rbi_n"], low: ["b", "c", "d"], rise: undefined, fall: d47l, pullUp: true },
  { name: "74LS153 data->Y", kind: "74ls153", edge: "1c0", out: "1y", low: ["/1g", "a", "b", "/2g"], rise: d153h, fall: d153l },
  { name: "74LS153 select->Y", kind: "74ls153", edge: "a", out: "1y", high: ["1c1"], low: ["/1g", "b", "1c0", "/2g"], rise: s153h, fall: s153l },
];

function benchCircuit(b: Bench, pw = PW): SimCircuit {
  const parts: Component[] = [vcc, pulse("e", TD, pw), part("u", b.kind)];
  const wires: Wire[] = [...power("u"), ...src("e", "u", b.edge), ...(b.high ?? []).map((p) => hi("u", p)), ...(b.low ?? []).map((p) => lo("u", p))];
  if (b.pullUp) {
    parts.push({ id: "rp", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } } as Component);
    wires.push(wire("rp", "a", "u", b.out), wire("rp", "b", "vcc", "pos"));
  }
  return { components: parts, wires };
}

describe("R167 phase 2: logic-family datasheet delays (core)", () => {
  beforeAll(async () => {
    await initCore();
  });

  for (const b of BENCHES) {
    it(`${b.name}: rise ${String(b.rise)} ns, fall ${String(b.fall)} ns, within 1 ns`, () => {
      const x = crossings(benchCircuit(b), ["e/pos", `u/${b.out}`], PW + 200 * NS);
      const [up, down] = x["e/pos"]!;
      const out = x[`u/${b.out}`]!;
      expect(out.length, `${b.out} switched twice`).toBe(2);
      const got = [(out[0]! - up!) / NS, (out[1]! - down!) / NS];
      if (b.rise !== undefined) expect(Math.abs(got[0]! - b.rise), `rise: measured ${got[0]!.toFixed(2)} ns, table ${b.rise} ns`).toBeLessThanOrEqual(1);
      if (b.fall !== undefined) expect(Math.abs(got[1]! - b.fall), `fall: measured ${got[1]!.toFixed(2)} ns, table ${b.fall} ns`).toBeLessThanOrEqual(1);
    });
  }

  it("a 5 ns pulse does not pass a 74LS00 (tpd 9/10 ns) nor an 8 ns one a 74LS86 (12/10 ns): inertial", () => {
    const nand = crossings(benchCircuit(BENCHES[0]!, 5 * NS), ["e/pos", "u/1y"], 60 * NS);
    expect(nand["e/pos"]!.length).toBe(2);
    expect(nand["u/1y"]).toEqual([]);
    const xor = crossings(benchCircuit(BENCHES[4]!, 8 * NS), ["e/pos", "u/1y"], 60 * NS);
    expect(xor["e/pos"]!.length).toBe(2);
    expect(xor["u/1y"]).toEqual([]);
  });

  it("a 74HC74 ripple chain (Q1 clocks FF2) moves Q2 at the summed CLK->Q delays", () => {
    const c: SimCircuit = {
      components: [vcc, pulse("e", TD, PW, 2 * PW), part("u", "74hc74")],
      wires: [
        ...power("u"), ...src("e", "u", "clk1"), ...["clr1_n", "pre1_n", "clr2_n", "pre2_n"].map((p) => hi("u", p)),
        wire("u", "q1_n", "u", "d1"), wire("u", "q1", "u", "clk2"), wire("u", "q2_n", "u", "d2"),
      ],
    };
    const x = crossings(c, ["e/pos", "u/q1", "u/q2"], 4 * 2 * PW);
    const clk = x["e/pos"]!.filter((_, i) => i % 2 === 0); // rising clock edges
    const [clkQ] = ns("74hc74", "clkQ");
    expect(x["u/q2"]!.length, "Q2 toggled").toBeGreaterThanOrEqual(2);
    for (const t2 of x["u/q2"]!) {
      const t0 = clk.filter((t) => t < t2).at(-1)!;
      expect(Math.abs((t2 - t0) / NS - 2 * clkQ), `Q2 at ${((t2 - t0) / NS).toFixed(2)} ns after CLK, 2 x ${clkQ} ns`).toBeLessThanOrEqual(1);
    }
  });

  it("the moved W1h rows (74HC74/595/165, CD4017B/4060B/4511B) resolve to the catalog figures they replaced", () => {
    for (const kind of ["74hc74", "74hc595", "74hc165", "cd4017", "cd4060", "cd4511"]) {
      const specs = specsForComponent({ id: "x", kind, pins: [], params: {} } as unknown as Component);
      const table = resolveDelayTail(kind, specs, 1);
      const catalogOnly = table.map(() => 0);
      for (const [k, pair] of (CORE_IC_DELAY_PAIRS[kind] ?? []).entries()) {
        const path = specs?.switching_ns?.[{ clkQ: "clk_q", preClrQ: "pre_clr_q", srclkQh: "srclk_qh", rclkQ: "rclk_q", srclrQh: "srclr_qh", oeEnable: "oe", oeDisable: "oe", shldQ: "shld_q", dataQ: "data_q", clrQ: "clr_q", clkCo: "clk_co", stageQ: "stage_q", dataSeg: "data_seg", blSeg: "bl_seg", ltSeg: "lt_seg" }[pair]!];
        const enable = pair.endsWith("Enable"), disable = pair.endsWith("Disable");
        const h = enable ? path?.tpzh : disable ? path?.tphz : path?.tplh ?? path?.tphl;
        const l = enable ? path?.tpzl : disable ? path?.tplz : path?.tphl ?? path?.tplh;
        catalogOnly[2 * k] = (h ?? 0) * NS;
        catalogOnly[2 * k + 1] = (l ?? h ?? 0) * NS;
      }
      expect(table.map((v) => Math.round(v / NS)), kind).toEqual(catalogOnly.map((v) => Math.round(v / NS)));
    }
  });
});
