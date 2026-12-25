/**
 * W4AVR-39 (W4-AVR phase 5b, the MAX7219, part B): a MAX7219 LED driver whose DIN, CLK and CS are a board's pins,
 * core against classic (compile/boards.ts `compileMax7219Kind`, core/src/mcu/avr/max7219.rs, ics.rs `update_mxs`,
 * CoreEngine `getDisplayState`). The sketch is classic's own max7219_frame fixture (DIN D11, CLK D13, CS D10: display
 * test off, no decode, scan limit 7, intensity 8, normal operation, then eight rows, then an empty loop), on the Uno
 * and the Nano, wired as the Arduino corpus board. Both engines step 100 us. The chip latches a command on CS's rise
 * (D10 = PB2), so the display changes on `physicalStep` of that rise's cycle (edge-steps.ts) on the core; classic's
 * step is written beside each, its recorded 0.10.0 limit (one step late on some rises outside the 16 steps after the
 * sketch turns the pins to outputs). Levels and currents hold to W0 (100 uV + 1e-3 |v|, 1 nA + 1e-3 |i|), core frame
 * `k` against classic's `k + 1`, off the pairs with a net a logic level apart.
 *
 * Fail-first: MAX7219_FAILFIRST=1 loads the core with max7219 out of the implemented kinds; every case then fails.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { expectEdges, physicalStep, traceDrives, type Edge } from "./edge-steps.js";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CoreUnsupportedError } from "../../src/core/errors.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

const H = 1e-4;
const KINDS = process.env.MAX7219_FAILFIRST ? new Set([...CORE_IMPLEMENTED_KINDS].filter((k) => k !== "max7219")) : CORE_IMPLEMENTED_KINDS;
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/max7219_frame.hex"), "utf8");
const ROWS = [0x3c, 0x42, 0x99, 0, 0, 0, 0, 0x81];
const FRAME = { kind: "max7219", rows: ROWS, intensity: 8, on: true };
const RESET = { kind: "max7219", rows: [0, 0, 0, 0, 0, 0, 0, 0], intensity: 0, on: false };

/** The step of the sketch's `n`th CS rise (from 0). */
const DRIVES = traceDrives(HEX, 0.004);
const csRise = (n: number): number => physicalStep(DRIVES("B2", "rise", n));
const shows = (rows: number[], intensity: number, on = true) => ({ kind: "max7219", rows: [...rows, ...Array<number>(8 - rows.length).fill(0)], intensity, on });
/** max7219_frame on a powered chip: [core step, classic's recorded step, the display from then on]. */
const FRAME_EDGES: Edge[] = [
  [1, 1, RESET],
  [csRise(1), 2, shows([], 0)],
  [csRise(4), 10, shows([], 8)],
  [csRise(6), 15, shows([60], 8)],
  [csRise(7), 18, shows([60, 66], 8)],
  [csRise(8), 20, shows([60, 66, 153], 8)],
  [csRise(9), 23, FRAME],
];
/** A chip that never decodes anything. */
const SILENT: Edge[] = [[1, 1, RESET]];

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}

const board = (id: string, kind: Board): Part => ({ id, kind, pins: boardPins(kind).map((p) => ({ id: p })), params: { vcc: 5, hex: HEX, usb_power: 1 } }) as Part;
const mx = (): Part => ({ id: "MX1", kind: "max7219", catalogUid: "max7219-matrix", pins: ["din", "clk", "cs", "vcc", "gnd"].map((id) => ({ id })), params: {} }) as Part;

/**
 * max7219_frame's corpus circuit (test/fixtures/arduino-corpus/max7219_frame.sim.json): `bus` maps a line to the
 * board pin on it (null: no wire), VCC on the board's 5V or, given `supplyV`, on a source of its own; `extra` adds a
 * resistor across 5V (a reload that changes nothing of the chip's).
 */
function mxCircuit(
  kind: Board,
  { bus = {} as Record<string, string | null>, supplyV = null as number | null, extra = false, gndReturn = true } = {},
): SimCircuit {
  const components: Part[] = [board("U1", kind), { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part, mx()];
  const wires: Wire[] = [wire("U1", "gnd", "G", "gnd")];
  // GATE37: `gndReturn` false puts GND on a 100 ohm resistor whose far leg is loose (no supply return).
  if (gndReturn) wires.push(wire("U1", "gnd", "MX1", "gnd"));
  else {
    components.push({ id: "RG", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 100 } } as Part);
    wires.push(wire("MX1", "gnd", "RG", "a"));
  }
  const lines: Record<string, string | null> = { din: "d11", clk: "d13", cs: "d10", ...bus };
  for (const [line, pin] of Object.entries(lines)) if (pin) wires.push(wire("U1", pin, "MX1", line));
  if (supplyV === null) wires.push(wire("U1", "5v", "MX1", "vcc"));
  else {
    components.push({ id: "VS", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: supplyV } } as Part);
    wires.push(wire("VS", "pos", "MX1", "vcc"), wire("VS", "neg", "U1", "gnd"));
  }
  if (extra) {
    components.push({ id: "R1", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } } as Part);
    wires.push(wire("U1", "5v", "R1", "a"), wire("U1", "gnd", "R1", "b"));
  }
  return { components, wires } as SimCircuit;
}

interface Frame {
  netV: Record<string, number>;
  elementI: Record<string, number>;
  display: string;
}

interface Run {
  classic: Frame[];
  core: Frame[];
  edits: number[];
}

/** Steps both engines to `seconds`; `edits` reloads both with a new circuit at a step. */
function runBoth(circuit: SimCircuit, seconds: number, edits: { at: number; circuit: SimCircuit }[] = []): Run {
  const classic = new SimEngine();
  classic.load(circuit);
  const core = new CoreEngine();
  core.load(circuit, KINDS);
  const out: Run = { classic: [], core: [], edits: edits.map((e) => e.at) };
  const steps = Math.round(seconds / H);
  // EDGEIC5: both engines run a board's first cycle AVR_START_UP_S after the load. The steps and the edits are the
  // sketch's own time, after an unrecorded lead of whole steps that covers the start-up.
  const lead = Math.ceil(AVR_START_UP_S / H);
  for (let i = 1; i <= lead; i++) {
    classic.step(H);
    core.advance(i * H);
  }
  for (let i = 1; i <= steps; i++) {
    for (const e of edits) {
      if (e.at === i) {
        classic.load(e.circuit);
        core.load(e.circuit, KINDS);
      }
    }
    classic.step(H);
    core.advance((lead + i) * H);
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() }, display: JSON.stringify(classic.getDisplayState().MX1) });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() }, display: JSON.stringify(core.getDisplayState().MX1) });
  }
  core.dispose();
  return out;
}

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

/**
 * The display changes on `edges`' steps on each engine; then core frame `k` against classic's `k + 1`, off the pair an
 * edit straddles: W0 off a net a level apart. With no `edges`, the display is held equal on every such pair instead.
 */
function expectAligned(run: Run, edges?: Edge[]): void {
  if (edges) expectEdges(run.classic.map((f) => f.display), run.core.map((f) => f.display), edges);
  const displays: string[] = [];
  let [v, i, compared, where] = [0, 0, 0, ""];
  for (let k = 0; k + 1 < run.core.length; k++) {
    const c = run.classic[k + 1]!;
    const o = run.core[k]!;
    // An edit lands on both engines at the same step, so the pair that straddles it is not the board's lag: skipped.
    if (run.edits.includes(k + 2) || run.edits.includes(k + 1)) continue;
    if (!edges && o.display !== c.display) displays.push(`frame ${k}: core ${o.display} classic ${c.display}`);
    if (Object.entries(c.netV).some(([net, want]) => Math.abs(o.netV[net]! - want) > 1)) continue;
    compared++;
    for (const [net, want] of Object.entries(c.netV)) {
      const r = w0V(o.netV[net]!, want);
      if (r > v) [v, where] = [r, `${where} | frame ${k} net ${net}: core ${o.netV[net]} classic ${want}`];
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      const r = w0I(o.elementI[id]!, want);
      if (r > i) [i, where] = [r, `${where} | frame ${k} I(${id}): core ${o.elementI[id]} classic ${want}`];
    }
  }
  expect(displays.slice(0, 3)).toEqual([]);
  expect(compared).toBeGreaterThan(run.core.length / 2);
  expect(v, where).toBeLessThanOrEqual(1);
  expect(i, where).toBeLessThanOrEqual(1);
}

const shown = (f: Frame): unknown => JSON.parse(f.display);

beforeAll(async () => {
  await initCore();
});

describe("a MAX7219 on a board's pins, core vs classic (W4AVR-39)", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: max7219_frame shows the sketch's rows on both, the display equal every step, W0 elsewhere`, () => {
      const run = runBoth(mxCircuit(kind), 0.03);
      expect(shown(run.classic.at(-1)!)).toEqual(FRAME);
      expect(shown(run.core.at(-1)!)).toEqual(FRAME);
      expect(shown(run.core[0]!)).toEqual(RESET);
      // 150 ohm across the board's 5V (the Nano's sits a Schottky drop lower).
      expect(run.core.at(-2)!.elementI.MX1).toBeCloseTo(run.classic.at(-1)!.elementI.MX1!, 6);
      expect(run.core.at(-1)!.elementI.MX1).toBeGreaterThan(0.03);
      expectAligned(run, FRAME_EDGES);
    });

    it(`${kind}: miswired (CS on a pin the sketch never drives; DIN and CLK swapped), the same display as classic`, () => {
      const run = runBoth(mxCircuit(kind, { bus: { cs: "d9" } }), 0.03);
      expect(shown(run.classic.at(-1)!)).toEqual(RESET);
      expectAligned(run, SILENT);
      const swapped = runBoth(mxCircuit(kind, { bus: { din: "d13", clk: "d11" } }), 0.03);
      expect(shown(swapped.classic.at(-1)!)).not.toEqual(FRAME);
      expectAligned(swapped, SILENT);
    });
  }

  it("power loss: below its window the chip hears nothing, shows its raw registers dark and draws nothing; below 2 V it forgets them and comes back at power-on, as classic", () => {
    // Powered at 3.5 V (below 4) through the sketch's setup: nothing decoded, and 5 V at step 100 finds the reset state.
    const late = runBoth(mxCircuit("arduino_uno", { supplyV: 3.5 }), 0.03, [{ at: 100, circuit: mxCircuit("arduino_uno", { supplyV: 5 }) }]);
    expect(shown(late.classic[50]!)).toEqual(RESET);
    expect(late.classic[50]!.elementI.MX1).toBe(0);
    expect(late.core[50]!.elementI.MX1).toBe(0);
    expect(shown(late.classic.at(-1)!)).toEqual(RESET);
    expectAligned(late, SILENT);
    // Written at 5 V, then an outage to 0 V and a return. MEMLOSS1 (ruling A, classic 8f120b00): below its forget level
    // (2.0 V) every register goes back to its power-on 0, so the raw rows are dark and empty, and the return finds the
    // chip at power-on (shut down) with nothing to show, as the sketch writes its frame only once.
    const outage = runBoth(mxCircuit("arduino_uno", { supplyV: 5 }), 0.03, [
      { at: 100, circuit: mxCircuit("arduino_uno", { supplyV: 0 }) },
      { at: 200, circuit: mxCircuit("arduino_uno", { supplyV: 5 }) },
    ]);
    expect(shown(outage.classic[90]!)).toEqual(FRAME);
    expect(shown(outage.classic[150]!)).toEqual(RESET);
    expect(shown(outage.core[150]!)).toEqual(RESET);
    expect(shown(outage.classic.at(-1)!)).toEqual(RESET);
    // The frame as on a powered chip; both forget at the outage's own step (the edit lands on both at once).
    expectAligned(outage, [...FRAME_EDGES, [100, 100, RESET]]);
  });

  it("GATE37: GND with no supply return (a loose resistor leg): the chip reads unpowered, decodes nothing and draws nothing on both, W0 elsewhere", () => {
    // Classic's _noSupplyReturnIds: the chip waits for a return, joins no section, and reads unpowered.
    const run = runBoth(mxCircuit("arduino_uno", { gndReturn: false }), 0.03);
    expect(shown(run.classic.at(-1)!)).toEqual(RESET);
    expect(shown(run.core.at(-1)!)).toEqual(RESET);
    expect(run.classic.at(-1)!.elementI.MX1 ?? 0).toBe(0);
    expect(run.core.at(-1)!.elementI.MX1 ?? 0).toBe(0);
    expectAligned(run, SILENT);
  });

  it("the registers are carried across a reload (a resistor added after the frame), as classic", () => {
    const run = runBoth(mxCircuit("arduino_nano"), 0.03, [{ at: 100, circuit: mxCircuit("arduino_nano", { extra: true }) }]);
    expect(shown(run.classic[150]!)).toEqual(FRAME);
    expect(shown(run.core[150]!)).toEqual(FRAME);
    expectAligned(run, FRAME_EDGES);
  });

  it("CS on a source, DIN on a second board, or CLK open, declines (topology:max7219-bus), where classic runs it", () => {
    const reasons = (c: SimCircuit): string[] => {
      const core = new CoreEngine();
      try {
        core.load(c, KINDS);
        return [];
      } catch (error) {
        return error instanceof CoreUnsupportedError ? [...error.reasons] : [String(error)];
      } finally {
        core.dispose();
      }
    };
    const onSource = mxCircuit("arduino_uno", { bus: { cs: null } });
    onSource.components.push({ id: "VG", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } } as Part);
    onSource.wires.push(wire("VG", "pos", "MX1", "cs"), wire("VG", "neg", "U1", "gnd"));
    const twoBoards = mxCircuit("arduino_uno", { bus: { din: null } });
    twoBoards.components.push(board("U2", "arduino_uno"));
    twoBoards.wires.push(wire("U2", "gnd", "G", "gnd"), wire("U2", "d11", "MX1", "din"));
    const open = mxCircuit("arduino_uno", { bus: { clk: null } });
    for (const c of [onSource, twoBoards, open]) {
      const classic = new SimEngine();
      classic.load(c);
      for (let i = 0; i < 10; i++) classic.step(H);
      expect(classic.getDisplayState().MX1).toBeDefined();
      expect(reasons(c)).toEqual(["topology:max7219-bus:MX1"]);
    }
  });

  // SILENT2: the board decodes the frames from its own edges, so a line the wire cannot follow still clocked. With
  // 1 uF on CLK (mcu-display-replay's case circuit, a program completing 0x0C01 and 0x0155) the core showed row 0 =
  // 0x55, on, where classic (whose `_solvedEdgeNodes` takes such a line from the solved wire) and the RC (a 125 ns
  // pulse into ~tens of us) show nothing. A line with anything but the board's pin and MAX7219s on it declines.
  it("a capacitor or a pull-up on a line declines (topology:max7219-line-load), where classic solves the wire", () => {
    const reasons = (c: SimCircuit): string[] => {
      const core = new CoreEngine();
      try {
        core.load(c, KINDS);
        return [];
      } catch (error) {
        return error instanceof CoreUnsupportedError ? [...error.reasons] : [String(error)];
      } finally {
        core.dispose();
      }
    };
    const capOnClk = mxCircuit("arduino_uno");
    capOnClk.components.push({ id: "CC", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 1e-6 } } as Part);
    capOnClk.wires.push(wire("U1", "d13", "CC", "a"), wire("CC", "b", "U1", "gnd"));
    const pullUpOnCs = mxCircuit("arduino_uno");
    pullUpOnCs.components.push({ id: "RP", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 10_000 } } as Part);
    pullUpOnCs.wires.push(wire("U1", "5v", "RP", "a"), wire("RP", "b", "MX1", "cs"));
    for (const c of [capOnClk, pullUpOnCs]) expect(reasons(c)).toEqual(["topology:max7219-line-load:MX1"]);
    expect(reasons(mxCircuit("arduino_uno")), "the bare bus still runs on the core").toEqual([]);
  });
});
