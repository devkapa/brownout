/**
 * W4AVR-38 (W4-AVR phase 5b, the HD44780, part B): a 16x2 character LCD whose bus is a board's pins, core against
 * classic (compile/boards.ts `compileHd44780Kind`, core/src/mcu/avr/hd44780.rs, ics.rs `update_lcds`, CoreEngine
 * `getDisplayState`). The sketch is classic's own hd44780_hello fixture (LiquidCrystal in 4-bit mode on RS D8, E D9,
 * D4-D7: "Hello, World!" on line 1, then an empty loop), on the Uno and the Nano, wired as the Arduino corpus board
 * (RW and V0 on GND, D0-D3 open). Both engines step 100 us; the core's frame `k` is held against classic's `k + 1` (a
 * board edge shows one step late on classic, the ruled MCU lag): the display equal on every pair, levels and currents
 * to W0 (100 uV + 1e-3 |v|, 1 nA + 1e-3 |i|) off the pairs with a net a logic level apart.
 *
 * Fail-first: HD44780_FAILFIRST=1 loads the core with hd44780 out of the implemented kinds; every case then fails.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { CoreUnsupportedError } from "../../src/core/errors.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

const H = 1e-4;
const KINDS = process.env.HD44780_FAILFIRST ? new Set([...CORE_IMPLEMENTED_KINDS].filter((k) => k !== "hd44780")) : CORE_IMPLEMENTED_KINDS;
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/hd44780_hello.hex"), "utf8");
const HELLO = { kind: "hd44780", lines: ["Hello, World!   ", " ".repeat(16)], on: true, cols: 16, rows: 2 };
const DARK = { kind: "hd44780", lines: [" ".repeat(16), " ".repeat(16)], on: false, cols: 16, rows: 2 };

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}

const board = (id: string, kind: Board): Part => ({ id, kind, pins: boardPins(kind).map((p) => ({ id: p })), params: { vcc: 5, hex: HEX, usb_power: 1 } }) as Part;
const LCD_PINS = ["vss", "vdd", "v0", "rs", "rw", "e", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"];
const lcd = (): Part => ({ id: "LCD1", kind: "hd44780", catalogUid: "hd44780-lcd", pins: LCD_PINS.map((id) => ({ id })), params: {} }) as Part;

/**
 * hd44780_hello's corpus circuit (test/fixtures/arduino-corpus/hd44780_hello.sim.json): `bus` maps an LCD line to
 * the board pin on it (null: no wire), VDD on the board's 5V or, given `supplyV`, on a source of its own; `extra` adds
 * a resistor across 5V (a reload that changes nothing of the LCD's).
 */
function lcdCircuit(kind: Board, { bus = {} as Record<string, string | null>, supplyV = null as number | null, extra = false } = {}): SimCircuit {
  const components: Part[] = [board("U1", kind), { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part, lcd()];
  const wires: Wire[] = [wire("U1", "gnd", "G", "gnd"), wire("U1", "gnd", "LCD1", "vss"), wire("U1", "gnd", "LCD1", "v0"), wire("U1", "gnd", "LCD1", "rw")];
  const lines: Record<string, string | null> = { rs: "d8", e: "d9", d4: "d4", d5: "d5", d6: "d6", d7: "d7", ...bus };
  for (const [line, pin] of Object.entries(lines)) if (pin) wires.push(wire("U1", pin, "LCD1", line));
  if (supplyV === null) wires.push(wire("U1", "5v", "LCD1", "vdd"));
  else {
    components.push({ id: "VS", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: supplyV } } as Part);
    wires.push(wire("VS", "pos", "LCD1", "vdd"), wire("VS", "neg", "U1", "gnd"));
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
  for (let i = 1; i <= steps; i++) {
    for (const e of edits) {
      if (e.at === i) {
        classic.load(e.circuit);
        core.load(e.circuit, KINDS);
      }
    }
    classic.step(H);
    core.advance(i * H);
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() }, display: JSON.stringify(classic.getDisplayState().LCD1) });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() }, display: JSON.stringify(core.getDisplayState().LCD1) });
  }
  core.dispose();
  return out;
}

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

/** Core frame `k` against classic's `k + 1`, off the pair an edit straddles: the display on every pair, W0 off a net a level apart. */
function expectAligned(run: Run): void {
  const displays: string[] = [];
  let [v, i, compared, where] = [0, 0, 0, ""];
  for (let k = 0; k + 1 < run.core.length; k++) {
    const c = run.classic[k + 1]!;
    const o = run.core[k]!;
    // An edit lands on both engines at the same step, so the pair that straddles it is not the board's lag: skipped.
    if (run.edits.includes(k + 2) || run.edits.includes(k + 1)) continue;
    if (o.display !== c.display) displays.push(`frame ${k}: core ${o.display} classic ${c.display}`);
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

describe("an HD44780 on a board's pins, core vs classic (W4AVR-38)", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: hd44780_hello shows "Hello, World!" on both, the display equal every step, W0 elsewhere`, () => {
      const run = runBoth(lcdCircuit(kind), 0.15);
      expect(shown(run.classic.at(-1)!)).toEqual(HELLO);
      expect(shown(run.core.at(-1)!)).toEqual(HELLO);
      expect(shown(run.core[0]!)).toEqual({ ...DARK, on: false });
      // 200 ohm across the board's 5V (the Nano's sits a Schottky drop lower).
      expect(run.core.at(-2)!.elementI.LCD1).toBeCloseTo(run.classic.at(-1)!.elementI.LCD1!, 6);
      expect(run.core.at(-1)!.elementI.LCD1).toBeGreaterThan(0.022);
      expectAligned(run);
    });

    it(`${kind}: miswired (E on a pin the sketch never drives; RS and D4 swapped), the same display as classic`, () => {
      const run = runBoth(lcdCircuit(kind, { bus: { e: "d10" } }), 0.15);
      expect(shown(run.classic.at(-1)!)).toEqual(DARK);
      expectAligned(run);
      const swapped = runBoth(lcdCircuit(kind, { bus: { rs: "d4", d4: "d8" } }), 0.15);
      expect(shown(swapped.classic.at(-1)!)).not.toEqual(HELLO);
      expectAligned(swapped);
    });
  }

  it("power loss: below its window the LCD hears nothing, shows dark and draws nothing; back up it shows its DDRAM, as classic", () => {
    // Powered at 4 V (below 4.5) through the start of the sketch's init: nothing decoded. 5 V at step 600, mid-init: the
    // rest of the init lands out of step (a nibble short), so the LCD shows garbage, dark, on both engines alike.
    const late = runBoth(lcdCircuit("arduino_uno", { supplyV: 4 }), 0.15, [{ at: 600, circuit: lcdCircuit("arduino_uno", { supplyV: 5 }) }]);
    expect(shown(late.classic[500]!)).toEqual(DARK);
    expect(late.classic[500]!.elementI.LCD1).toBe(0);
    expect(shown(late.classic.at(-1)!)).not.toEqual(HELLO);
    expect(shown(late.classic.at(-1)!)).not.toEqual(DARK);
    expectAligned(late);
    // Printed at 5 V, then an outage and a return: the text comes back on both (classic keeps the DDRAM).
    const outage = runBoth(lcdCircuit("arduino_uno", { supplyV: 5 }), 0.15, [
      { at: 1200, circuit: lcdCircuit("arduino_uno", { supplyV: 0 }) },
      { at: 1400, circuit: lcdCircuit("arduino_uno", { supplyV: 5 }) },
    ]);
    expect(shown(outage.classic[1300]!)).toEqual(DARK);
    expect(shown(outage.core[1300]!)).toEqual(DARK);
    expect(shown(outage.classic.at(-1)!)).toEqual(HELLO);
    expectAligned(outage);
  });

  it("the controller is carried across a reload (a resistor added after the text), as classic", () => {
    const run = runBoth(lcdCircuit("arduino_nano"), 0.15, [{ at: 1000, circuit: lcdCircuit("arduino_nano", { extra: true }) }]);
    expect(shown(run.classic[1100]!)).toEqual(HELLO);
    expect(shown(run.core[1100]!)).toEqual(HELLO);
    expectAligned(run);
  });

  it("E on a source, or the bus across two boards, declines (topology:hd44780-bus), where classic runs it", () => {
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
    const onSource = lcdCircuit("arduino_uno", { bus: { e: null } });
    onSource.components.push({ id: "VG", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 0 } } as Part);
    onSource.wires.push(wire("VG", "pos", "LCD1", "e"), wire("VG", "neg", "U1", "gnd"));
    const twoBoards = lcdCircuit("arduino_uno", { bus: { d7: null } });
    twoBoards.components.push(board("U2", "arduino_uno"));
    twoBoards.wires.push(wire("U2", "gnd", "G", "gnd"), wire("U2", "d7", "LCD1", "d7"));
    for (const c of [onSource, twoBoards]) {
      const classic = new SimEngine();
      classic.load(c);
      for (let i = 0; i < 10; i++) classic.step(H);
      expect(classic.getDisplayState().LCD1).toBeDefined();
      expect(reasons(c)).toEqual(["topology:hd44780-bus:LCD1"]);
    }
  });
});
