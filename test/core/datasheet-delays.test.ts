/**
 * R167 phase 1 (DLY1): the memory and bus parts switch at their datasheet
 * delays (src/parts/datasheet-delays.ts) in the CORE. Phase 1 is core only:
 * the classic engine keeps its own timing (74LS package delay from the step
 * end), so it is not benched here.
 *
 * (a) the course race: OR -> 74LS157 -> /WE vs 74LS161 -> 28C16 data;
 * (b) each part's delay from a scripted 1 ns edge, within 1 ns of the table;
 * (c) a pulse shorter than the delay does not propagate (inertial delay).
 *
 * Every bench advances the core to 10 ns before the edge, then samples a
 * 0.25 ns grid, so a measured delay is good to the grid plus the input's
 * switching level on the 1 ns ramp.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { datasheetDataDelayS, datasheetPairS } from "../../src/parts/datasheet-delays.js";
import { hi, lo, part, power, pulse, raceCircuit, ROM_0_FF, src, vcc, wire } from "../helpers/dly1-circuits.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const TD = 1e-6;
const GRID = 0.25e-9;
const NS = 1e-9;

/**
 * Times (s, from TD) at which each watched pin's net crosses 2.5 V, in order. The core is event-driven: it is advanced
 * on a 0.25 ns grid and read at each point (the host's fixed grid is floored at its 10 ns H_MIN).
 */
function crossings(circuit: SimCircuit, pins: readonly string[], windowS: number): Record<string, number[]> {
  const out: Record<string, number[]> = Object.fromEntries(pins.map((p) => [p, []]));
  let last: boolean[] | undefined;
  const sample = (t: number, netV: Record<string, number>, nets: readonly string[]) => {
    const now = nets.map((n) => (netV[n] ?? 0) > 2.5);
    if (last) now.forEach((v, i) => v !== last![i] && out[pins[i]!]!.push(t - TD));
    last = now;
  };
  const steps = Math.round((windowS + 10 * NS) / GRID);
  const core = new CoreEngine();
  try {
    core.load(circuit);
    const nets = pins.map((p) => core.getNetIdForPin(p.split("/")[0]!, p.split("/")[1]!)!);
    core.advance(TD - 10 * NS);
    for (let k = 1; k <= steps; k++) {
      const t = TD - 10 * NS + k * GRID;
      core.advance(t);
      sample(t, core.getNetV(), nets);
    }
  } finally {
    core.dispose();
  }
  return out;
}

const pairNs = (kind: string, pair: string, dir: 0 | 1) => datasheetPairS(kind, pair)![dir] / NS;
const dataNs = (kind: string) => datasheetDataDelayS(kind)! / NS;
const PKG_LS = 20; // the 74LS32 keeps the package delay until R167 phase 2

beforeAll(async () => {
  await initCore();
});

describe("R167 datasheet delays (core)", () => {
  it("(a) the course race: the ROM's data lands ~130 ns after /WE, not before it", () => {
    const x = crossings(raceCircuit(TD), ["clk/pos", "mux/1y", "rom/io0"], 300 * NS);
    const edge = x["clk/pos"]![0]!;
    const we = x["mux/1y"]![0]! - edge;
    const data = x["rom/io0"]![0]! - edge;
    // /WE: LS32 (package) + LS157 select tPLH. Data: LS161 CLK->QA tPLH + 28C16 tACC.
    expect(we / NS).toBeCloseTo(PKG_LS + pairNs("74ls157", "select", 0), -0.3);
    expect(data / NS).toBeCloseTo(pairNs("74ls161", "clkQ", 0) + pairNs("28c16", "addrIo", 0), -0.3);
    expect((data - we) / NS).toBeGreaterThan(120);
  });

  interface Bench {
    name: string;
    parts: Component[];
    wires: Wire[];
    /** The edge's source and what it drives; `fall` drives 5 -> 0 V. */
    edge: { to: string; pin: string; fall?: boolean };
    out: string;
    /** A pull on the output net for an enable/disable path. */
    pull?: "up" | "down";
    ns: number;
  }

  const r10k = (id: string, a: [string, string], b: [string, string]): [Component, Wire[]] => [
    { id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 10_000 } },
    [wire(id, "a", ...a), wire(id, "b", ...b)],
  ];

  const mux = (extra: Wire[]): Pick<Bench, "parts" | "wires"> => ({
    parts: [part("u", "74ls157")],
    wires: [...power("u"), lo("u", "/oe"), ...extra],
  });
  const benches: Bench[] = [
    { name: "157 A->Y", ...mux([lo("u", "sel"), lo("u", "1b")]), edge: { to: "u", pin: "1a" }, out: "u/1y", ns: dataNs("74ls157") },
    { name: "157 select->Y rise", ...mux([lo("u", "1a"), hi("u", "1b")]), edge: { to: "u", pin: "sel" }, out: "u/1y", ns: pairNs("74ls157", "select", 0) },
    { name: "157 select->Y fall", ...mux([hi("u", "1a"), lo("u", "1b")]), edge: { to: "u", pin: "sel" }, out: "u/1y", ns: pairNs("74ls157", "select", 1) },
    { name: "157 strobe->Y", parts: [part("u", "74ls157")], wires: [...power("u"), lo("u", "sel"), hi("u", "1a")], edge: { to: "u", pin: "/oe", fall: true }, out: "u/1y", ns: pairNs("74ls157", "strobe", 0) },
    { name: "245 A->B", parts: [part("u", "74ls245")], wires: [...power("u"), hi("u", "dir"), lo("u", "/oe")], edge: { to: "u", pin: "a1" }, out: "u/b1", ns: dataNs("74ls245") },
    { name: "245 /OE enable (Z->H)", parts: [part("u", "74ls245")], wires: [...power("u"), hi("u", "dir"), hi("u", "a1")], edge: { to: "u", pin: "/oe", fall: true }, out: "u/b1", pull: "down", ns: pairNs("74ls245", "oeEnable", 0) },
    { name: "245 /OE disable (H->Z)", parts: [part("u", "74ls245")], wires: [...power("u"), hi("u", "dir"), hi("u", "a1")], edge: { to: "u", pin: "/oe" }, out: "u/b1", pull: "down", ns: pairNs("74ls245", "oeDisable", 0) },
    { name: "161 CLK->QA", parts: [part("u", "74ls161")], wires: [...power("u"), ...["/clr", "/load", "enp", "ent"].map((p) => hi("u", p)), ...["a", "b", "c", "d"].map((p) => lo("u", p))], edge: { to: "u", pin: "clk" }, out: "u/qa", ns: pairNs("74ls161", "clkQ", 0) },
    // /LOAD low loads 1111 on the edge: RCO rises with the count reaching 15.
    { name: "161 CLK->RCO", parts: [part("u", "74ls161")], wires: [...power("u"), ...["/clr", "enp", "ent"].map((p) => hi("u", p)), lo("u", "/load"), ...["a", "b", "c", "d"].map((p) => hi("u", p))], edge: { to: "u", pin: "clk" }, out: "u/rco", ns: pairNs("74ls161", "clkRco", 0) },
    { name: "173 CLK->Q", parts: [part("u", "74ls173")], wires: [...power("u"), lo("u", "m"), lo("u", "n"), lo("u", "g1"), lo("u", "g2"), lo("u", "/clr"), hi("u", "d1"), ...["d2", "d3", "d4"].map((p) => lo("u", p))], edge: { to: "u", pin: "clk" }, out: "u/q1", ns: pairNs("74ls173", "clkQ", 0) },
    { name: "28C16 A0->IO", parts: [part("u", "28c16", { contents: ROM_0_FF })], wires: [...power("u"), lo("u", "/ce"), lo("u", "/oe"), hi("u", "/we"), ...Array.from({ length: 10 }, (_, i) => lo("u", `a${i + 1}`))], edge: { to: "u", pin: "a0" }, out: "u/io0", ns: pairNs("28c16", "addrIo", 0) },
    { name: "28C16 /OE enable (Z->H)", parts: [part("u", "28c16", { contents: ROM_0_FF })], wires: [...power("u"), lo("u", "/ce"), hi("u", "/we"), hi("u", "a0"), ...Array.from({ length: 10 }, (_, i) => lo("u", `a${i + 1}`))], edge: { to: "u", pin: "/oe", fall: true }, out: "u/io0", pull: "down", ns: pairNs("28c16", "oeEnable", 0) },
    { name: "28C16 /OE disable (H->Z)", parts: [part("u", "28c16", { contents: ROM_0_FF })], wires: [...power("u"), lo("u", "/ce"), hi("u", "/we"), hi("u", "a0"), ...Array.from({ length: 10 }, (_, i) => lo("u", `a${i + 1}`))], edge: { to: "u", pin: "/oe" }, out: "u/io0", pull: "down", ns: pairNs("28c16", "oeDisable", 0) },
  ];

  it.each(benches)("(b) $name within 1 ns of the table", (b) => {
    const parts: Component[] = [vcc, ...b.parts, pulse("e", TD, 1e-3, 0, b.edge.fall ? 5 : 0, b.edge.fall ? 0 : 5)];
    const wires: Wire[] = [...b.wires, ...src("e", b.edge.to, b.edge.pin)];
    if (b.pull) {
      const [c, w] = r10k("rp", [b.out.split("/")[0]!, b.out.split("/")[1]!], b.pull === "up" ? ["vcc", "pos"] : ["vcc", "neg"]);
      parts.push(c);
      wires.push(...w);
    }
    const x = crossings({ components: parts, wires }, ["e/pos", b.out], b.ns * NS + 100 * NS);
    const edge = x["e/pos"]![0]!;
    const out = x[b.out]!;
    expect(out.length, `${b.out} switched once`).toBe(1);
    expect(Math.abs((out[0]! - edge) / NS - b.ns), `measured ${((out[0]! - edge) / NS).toFixed(2)} ns, table ${b.ns} ns`).toBeLessThanOrEqual(1);
  });

  it("(c) an address glitch shorter than tACC does not reach the 28C16's data", () => {
    const glitch = 60 * NS; // < 150 ns tACC
    const c: SimCircuit = {
      components: [vcc, part("u", "28c16", { contents: ROM_0_FF }), pulse("e", TD, glitch)],
      wires: [...power("u"), lo("u", "/ce"), lo("u", "/oe"), hi("u", "/we"), ...Array.from({ length: 10 }, (_, i) => lo("u", `a${i + 1}`)), ...src("e", "u", "a0")],
    };
    const x = crossings(c, ["e/pos", "u/io0"], 300 * NS);
    expect(x["e/pos"]!.length).toBe(2);
    expect(x["u/io0"]).toEqual([]);
  });

  it("(c) a 5 ns data pulse does not pass a 74LS157 (tpd 9 ns)", () => {
    const c: SimCircuit = {
      components: [vcc, part("u", "74ls157"), pulse("e", TD, 5 * NS)],
      wires: [...power("u"), lo("u", "/oe"), lo("u", "sel"), lo("u", "1b"), ...src("e", "u", "1a")],
    };
    const x = crossings(c, ["e/pos", "u/1y"], 60 * NS);
    expect(x["e/pos"]!.length).toBe(2);
    expect(x["u/1y"]).toEqual([]);
  });
});
