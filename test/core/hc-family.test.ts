/**
 * HC (2026-12-13): the 74HC logic family (74HC00/02/04/08/32/86/283) and the 7402 quad NOR (74LS02, 74HC02),
 * on both engines.
 *
 * - Truth tables: classic and the core reach the same output levels, and the same node voltages within W0
 *   (R172: 100 uV + 1e-3 |v|), on catalog parts (their real pinouts: the 7402's pin 1 is 1Y).
 * - HC input thresholds (TI: VIH 3.15 V / VIL 1.35 V at VCC 4.5 V, 0.7 / 0.3 VCC): 1.2 V is LOW to an HC input
 *   while it sits inside the LS band (0.8-2.0 V); 2.2 V is HIGH to an LS input while it sits inside the HC band.
 * - Output drive into a 1 k load: HC 50 ohm (VOH 4.3 V typ at -4 mA), LS 156 ohm (io_max 8 mA), both engines.
 * - Delays (core, R167): each kind's datasheet tpd from a scripted edge within 1 ns (src/parts/datasheet-delays.ts,
 *   figures repeated here so a table edit cannot pass silently). Classic keeps its package delay (R167 phase 1).
 */
import { afterAll, beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CORE_IC_FAM_CMOS_RATIO, CORE_IC_FAM_TTL, CORE_IC_PARAM } from "../../src/core/kinds.js";
import { icBaseParams } from "../../src/core/compile/ics.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { datasheetDataDelayS, datasheetPairS } from "../../src/parts/datasheet-delays.js";
import { BUNDLED_DEFAULT_PARTS, resetPartLibrary } from "../../src/parts/part-library.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const NS = 1e-9;
const QUAD = ["74ls02", "74hc00", "74hc02", "74hc08", "74hc32", "74hc86"] as const;
const GATE: Readonly<Record<string, (a: boolean, b: boolean) => boolean>> = {
  "74ls02": (a, b) => !(a || b),
  "74hc02": (a, b) => !(a || b),
  "74hc00": (a, b) => !(a && b),
  "74hc08": (a, b) => a && b,
  "74hc32": (a, b) => a || b,
  "74hc86": (a, b) => a !== b,
};

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const vsrc = (id: string, voltage: number): Component => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } });
const hi = (id: string, pin: string): Wire => wire("vcc", "pos", id, pin);
const lo = (id: string, pin: string): Wire => wire("vcc", "neg", id, pin);
const power = (id: string): Wire[] => [hi(id, "vcc"), lo(id, "gnd")];
const res = (id: string, ohms: number): Component => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: ohms } });

function ic(id: string, kind: string): Component {
  const p = BUNDLED_DEFAULT_PARTS.find((x) => x.kind === kind);
  if (!p) throw new Error(`no bundled catalog part for ${kind}`);
  return { id, kind, catalogUid: p.uid, pins: p.pin_layout.map((x) => ({ id: x.id })), params: {} };
}

/** Both engines run `c` for 20 us (1 us steps); every listed pin's level (> VCC/2) and voltage, per engine. */
function runBoth(c: SimCircuit, pins: readonly string[]): { classic: number[]; core: number[] } {
  const classic = new SimEngine();
  classic.load(c);
  const core = new CoreEngine();
  try {
    core.load(c);
    for (let k = 1; k <= 20; k++) {
      classic.step(1e-6);
      core.advance(k * 1e-6);
    }
    const read = (netV: Readonly<Record<string, number>>, id: (c: string, p: string) => string | number | undefined) =>
      pins.map((p) => {
        const [comp, pin] = p.split("/") as [string, string];
        const net = id(comp, pin);
        if (net === undefined) throw new Error(`no net for ${p}`);
        return netV[net] ?? 0;
      });
    return {
      classic: read(classic.getNetV(), (a, b) => classic.getNetIdForPin(a, b)),
      core: read(core.getNetV(), (a, b) => core.getNetIdForPin(a, b)),
    };
  } finally {
    core.dispose();
  }
}

/** W0 (R172): |dv| <= 100 uV + 1e-3 |v|. */
function expectW0(core: number[], classic: number[], pins: readonly string[]): void {
  core.forEach((v, i) => {
    const ref = classic[i]!;
    expect(Math.abs(v - ref), `${pins[i]}: core ${v} V, classic ${ref} V`).toBeLessThanOrEqual(100e-6 + 1e-3 * Math.abs(ref));
  });
}

beforeAll(async () => {
  await initCore();
});
afterAll(() => resetPartLibrary());

describe("HC: truth tables on both engines (classic = core within W0)", () => {
  for (const kind of QUAD) {
    it(`${kind}: gate g takes the combination g (00, 01, 10, 11)`, () => {
      const wires: Wire[] = [...power("u")];
      for (let g = 0; g < 4; g++) {
        const [a, b] = [(g & 2) !== 0, (g & 1) !== 0];
        wires.push((a ? hi : lo)("u", `${g + 1}a`), (b ? hi : lo)("u", `${g + 1}b`));
      }
      const pins = [1, 2, 3, 4].map((g) => `u/${g}y`);
      const { classic, core } = runBoth({ components: [vsrc("vcc", 5), ic("u", kind)], wires }, pins);
      const want = [0, 1, 2, 3].map((g) => GATE[kind]!((g & 2) !== 0, (g & 1) !== 0));
      expect(classic.map((v) => v > 2.5), "classic").toEqual(want);
      expect(core.map((v) => v > 2.5), "core").toEqual(want);
      expectW0(core, classic, pins);
    });
  }

  it("74hc04: six inverters, inputs 1 0 1 0 1 0", () => {
    const wires: Wire[] = [...power("u"), ...[1, 2, 3, 4, 5, 6].map((g) => (g % 2 === 1 ? hi : lo)("u", `${g}a`))];
    const pins = [1, 2, 3, 4, 5, 6].map((g) => `u/${g}y`);
    const { classic, core } = runBoth({ components: [vsrc("vcc", 5), ic("u", "74hc04")], wires }, pins);
    const want = [false, true, false, true, false, true];
    expect(classic.map((v) => v > 2.5)).toEqual(want);
    expect(core.map((v) => v > 2.5)).toEqual(want);
    expectW0(core, classic, pins);
  });

  for (const [a, b, c0] of [[0, 0, 0], [5, 3, 0], [15, 1, 0], [9, 6, 1], [15, 15, 1]] as const) {
    it(`74hc283: ${a} + ${b} + ${c0}`, () => {
      const bit = (v: number, i: number) => ((v >> i) & 1) === 1;
      const wires: Wire[] = [...power("u"), (c0 ? hi : lo)("u", "c0")];
      for (let i = 0; i < 4; i++) wires.push((bit(a, i) ? hi : lo)("u", `a${i + 1}`), (bit(b, i) ? hi : lo)("u", `b${i + 1}`));
      const pins = ["u/s1", "u/s2", "u/s3", "u/s4", "u/c4"];
      const { classic, core } = runBoth({ components: [vsrc("vcc", 5), ic("u", "74hc283")], wires }, pins);
      const sum = a + b + c0;
      const want = [0, 1, 2, 3, 4].map((i) => bit(sum, i));
      expect(classic.map((v) => v > 2.5), "classic").toEqual(want);
      expect(core.map((v) => v > 2.5), "core").toEqual(want);
      expectW0(core, classic, pins);
    });
  }
});

describe("HC: input thresholds are HC CMOS (0.3 / 0.7 VCC), not LS-TTL", () => {
  it("compiles every HC kind with the supply-ratioed CMOS rule and 25 mA drive, the 74LS02 with LS-TTL 0.8 / 2.0 V and 8 mA", () => {
    for (const kind of ["74hc00", "74hc02", "74hc04", "74hc08", "74hc32", "74hc86", "74hc283"]) {
      const p = icBaseParams(ic("u", kind));
      expect([p[CORE_IC_PARAM.famFlags], p[CORE_IC_PARAM.vilFixed], p[CORE_IC_PARAM.vihFixed], p[CORE_IC_PARAM.ioMax]], kind).toEqual([CORE_IC_FAM_CMOS_RATIO, 0, 0, 0.025]);
    }
    const ls = icBaseParams(ic("u", "74ls02"));
    expect([ls[CORE_IC_PARAM.famFlags], ls[CORE_IC_PARAM.vil], ls[CORE_IC_PARAM.vih], ls[CORE_IC_PARAM.ioMax]]).toEqual([CORE_IC_FAM_TTL, 0.8, 2, 0.008]);
  });

  it("1.2 V reads LOW to the 74HC02 (VIL 1.5 V at 5 V) and 2.2 V reads HIGH to the 74LS02 (VIH 2.0 V); 3.6 V HIGH to the 74HC04", () => {
    // hc: 1a = 1.2 V, 1b = 0 -> NOR HIGH. ls: 1a = 2.2 V, 1b = 0 -> NOR LOW. inv: 1a = 3.6 V -> LOW, 2a = 1.2 V -> HIGH.
    const c: SimCircuit = {
      components: [vsrc("vcc", 5), vsrc("v12", 1.2), vsrc("v22", 2.2), vsrc("v36", 3.6), ic("hc", "74hc02"), ic("ls", "74ls02"), ic("inv", "74hc04")],
      wires: [
        ...power("hc"), ...power("ls"), ...power("inv"),
        ...["v12", "v22", "v36"].map((s) => wire(s, "neg", "vcc", "neg")),
        wire("v12", "pos", "hc", "1a"), lo("hc", "1b"),
        wire("v22", "pos", "ls", "1a"), lo("ls", "1b"),
        wire("v36", "pos", "inv", "1a"), wire("v12", "pos", "inv", "2a"),
      ],
    };
    const pins = ["hc/1y", "ls/1y", "inv/1y", "inv/2y"];
    const { classic, core } = runBoth(c, pins);
    const want = [true, false, false, true];
    expect(classic.map((v) => v > 2.5), "classic").toEqual(want);
    expect(core.map((v) => v > 2.5), "core").toEqual(want);
    expectW0(core, classic, pins);
  });
});

describe("HC: output drive into a load (both engines)", () => {
  it("HC 50 ohm and LS 156 ohm: 1 k to ground on a HIGH output, 1 k to 5 V on a LOW one", () => {
    const c: SimCircuit = {
      components: [vsrc("vcc", 5), ic("hc", "74hc04"), ic("ls", "74ls02"), res("r1", 1000), res("r2", 1000), res("r3", 1000)],
      wires: [
        ...power("hc"), ...power("ls"),
        lo("hc", "1a"), wire("hc", "1y", "r1", "a"), lo("r1", "b"), // HIGH into 1 k to ground
        hi("hc", "2a"), wire("hc", "2y", "r2", "a"), hi("r2", "b"), // LOW against 1 k to 5 V
        lo("ls", "1a"), lo("ls", "1b"), wire("ls", "1y", "r3", "a"), lo("r3", "b"), // LS NOR HIGH into 1 k
      ],
    };
    const pins = ["hc/1y", "hc/2y", "ls/1y"];
    const { classic, core } = runBoth(c, pins);
    const want = [(5 * 1000) / 1050, (5 * 50) / 1050, (5 * 1000) / (1000 + 5 / (0.008 * 4))];
    for (const [i, v] of want.entries()) {
      expect(Math.abs(classic[i]! - v), `classic ${pins[i]} ${classic[i]} vs ${v}`).toBeLessThan(5e-3);
      expect(Math.abs(core[i]! - v), `core ${pins[i]} ${core[i]} vs ${v}`).toBeLessThan(5e-3);
    }
    expectW0(core, classic, pins);
  });
});

// ---- delays (core): the DLY2 bench, 0.25 ns grid -------------------------------------------------------------
const TD = 1e-6;
const GRID = 0.25e-9;
const PW = 200 * NS;
const pulse = (id: string, td: number, pw: number): Component =>
  ({ id, kind: "pulse_source", pins: [{ id: "pos" }, { id: "neg" }], params: { v1: 0, v2: 5, td, tr: 1e-9, tf: 1e-9, pw, per: 0 } });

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

interface Bench {
  kind: string;
  edge: string;
  out: string;
  high?: string[];
  low?: string[];
  /** Datasheet ns (TI, see datasheet-delays.ts) of the output move caused by the input's rise, then its fall. */
  rise: number;
  fall: number;
}
const BENCHES: Bench[] = [
  { kind: "74ls02", edge: "1a", out: "1y", low: ["1b"], rise: 10, fall: 10 },
  { kind: "74hc02", edge: "1a", out: "1y", low: ["1b"], rise: 9, fall: 9 },
  { kind: "74hc00", edge: "1a", out: "1y", high: ["1b"], rise: 9, fall: 9 },
  { kind: "74hc04", edge: "1a", out: "1y", rise: 9, fall: 9 },
  { kind: "74hc08", edge: "1a", out: "1y", high: ["1b"], rise: 10, fall: 10 },
  { kind: "74hc32", edge: "1a", out: "1y", low: ["1b"], rise: 10, fall: 10 },
  { kind: "74hc86", edge: "1a", out: "1y", low: ["1b"], rise: 12, fall: 12 },
  { kind: "74hc86", edge: "1a", out: "1y", high: ["1b"], rise: 12, fall: 12 },
  { kind: "74hc283", edge: "a1", out: "s1", low: ["b1", "a2", "b2", "a3", "b3", "a4", "b4", "c0"], rise: 18, fall: 18 },
  { kind: "74hc283", edge: "a4", out: "c4", high: ["b4"], low: ["a1", "b1", "a2", "b2", "a3", "b3", "c0"], rise: 16, fall: 16 },
];

describe("HC: datasheet delays in the core (R167), within 1 ns", () => {
  it("the table carries the figures the benches expect", () => {
    for (const [kind, ns] of [["74ls02", 10], ["74hc00", 9], ["74hc02", 9], ["74hc04", 9], ["74hc08", 10], ["74hc32", 10], ["74hc86", 12]] as const) {
      expect(Math.round(datasheetDataDelayS(kind)! / NS), kind).toBe(ns);
    }
    expect(datasheetPairS("74hc283", "sum")!.map((s) => Math.round(s / NS))).toEqual([18, 18]);
    expect(datasheetPairS("74hc283", "carry")!.map((s) => Math.round(s / NS))).toEqual([16, 16]);
  });

  for (const b of BENCHES) {
    it(`${b.kind} ${b.edge}->${b.out}${b.high ? ` (${b.high.join(",")} HIGH)` : ""}: ${b.rise} / ${b.fall} ns`, () => {
      const c: SimCircuit = {
        components: [vsrc("vcc", 5), pulse("e", TD, PW), ic("u", b.kind)],
        wires: [...power("u"), wire("e", "pos", "u", b.edge), wire("e", "neg", "vcc", "neg"), ...(b.high ?? []).map((p) => hi("u", p)), ...(b.low ?? []).map((p) => lo("u", p))],
      };
      const x = crossings(c, ["e/pos", `u/${b.out}`], PW + 200 * NS);
      const [up, down] = x["e/pos"]!;
      const out = x[`u/${b.out}`]!;
      expect(out.length, `${b.out} switched twice`).toBe(2);
      const got = [(out[0]! - up!) / NS, (out[1]! - down!) / NS];
      expect(Math.abs(got[0]! - b.rise), `rise: measured ${got[0]!.toFixed(2)} ns, datasheet ${b.rise} ns`).toBeLessThanOrEqual(1);
      expect(Math.abs(got[1]! - b.fall), `fall: measured ${got[1]!.toFixed(2)} ns, datasheet ${b.fall} ns`).toBeLessThanOrEqual(1);
    });
  }

  it("a 5 ns pulse does not pass a 74HC00 (tpd 9 ns): inertial", () => {
    const c: SimCircuit = {
      components: [vsrc("vcc", 5), pulse("e", TD, 5 * NS), ic("u", "74hc00")],
      wires: [...power("u"), wire("e", "pos", "u", "1a"), wire("e", "neg", "vcc", "neg"), hi("u", "1b")],
    };
    const x = crossings(c, ["e/pos", "u/1y"], 60 * NS);
    expect(x["e/pos"]!.length).toBe(2);
    expect(x["u/1y"]).toEqual([]);
  });
});
