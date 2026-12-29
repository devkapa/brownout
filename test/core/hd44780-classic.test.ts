/**
 * W4AVR-38 (W4-AVR phase 5b, the HD44780, part B): a 16x2 character LCD whose bus is a board's pins, core against
 * classic (compile/boards.ts `compileHd44780Kind`, core/src/mcu/avr/hd44780.rs, ics.rs `update_lcds`, CoreEngine
 * `getDisplayState`). The sketch is classic's own hd44780_hello fixture (LiquidCrystal in 4-bit mode on RS D8, E D9,
 * D4-D7: "Hello, World!" on line 1, then an empty loop), on the Uno and the Nano, wired as the Arduino corpus board
 * (RW and V0 on GND, D0-D3 open). Both engines step 100 us. The controller latches on E's fall, so the display changes
 * on `physicalStep` of that fall's cycle (edge-steps.ts) on the core; classic's step is written beside each, its
 * recorded 0.10.0 limit (one step late on some falls outside the 16 steps after the sketch turns the pins to outputs).
 * Levels and currents hold to W0 (100 uV + 1e-3 |v|, 1 nA + 1e-3 |i|), core frame `k` against classic's `k + 1`, off
 * the pairs with a net a logic level apart.
 *
 * Fail-first: HD44780_FAILFIRST=1 loads the core with hd44780 out of the implemented kinds; every case then fails.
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
const KINDS = process.env.HD44780_FAILFIRST ? new Set([...CORE_IMPLEMENTED_KINDS].filter((k) => k !== "hd44780")) : CORE_IMPLEMENTED_KINDS;
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/hd44780_hello.hex"), "utf8");
const HELLO = { kind: "hd44780", lines: ["Hello, World!   ", " ".repeat(16)], on: true, cols: 16, rows: 2 };
const DARK = { kind: "hd44780", lines: [" ".repeat(16), " ".repeat(16)], on: false, cols: 16, rows: 2 };

/** An LCD's display: line 1's text, lit or dark. */
const view = (text: string, on = true) => ({ ...HELLO, lines: [text.padEnd(16), " ".repeat(16)], on });
const BLANK = view("", false);
/** The step of the `n`th fall (from 0) of hd44780_hello's E (D9 = PB1). */
const DRIVES = traceDrives(HEX, 0.07);
const eFall = (n: number): number => physicalStep(DRIVES("B1", "fall", n));
/** The same on avr8js's own timing (AVRCYC3): classic's step where it places a drive with no lag of its own. */
const CLASSIC_DRIVES = traceDrives(HEX, 0.07, "classic");
const eFallClassic = (n: number): number => physicalStep(CLASSIC_DRIVES("B1", "fall", n));
/** The falls that light the display and print each character of "Hello, World!". */
const HELLO_FALLS = [7, 13, 15, 17, 19, 21, 23, 27, 29, 31, 33, 35, 37];
/** Classic's recorded steps for the light and the thirteen characters. */
/** How many characters each of them leaves shown (the space after the comma shows with the W). */
const SHOWN = [0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13];
const CLASSIC_HELLO = [564, 591, 594, 596, 599, 602, 604, 609, 612, 614, 617, 620, 622];
const helloSteps = (): number[] => HELLO_FALLS.map(eFall);
const helloEdges = (classic = CLASSIC_HELLO, value: (chars: number) => unknown = (n) => (n < 0 ? BLANK : view("Hello, World!".slice(0, n)))): Edge[] => [
  [1, 1, value(-1)],
  ...HELLO_FALLS.map((fall, n): Edge => [eFall(fall), classic[n]!, value(SHOWN[n]!)]),
];

/** A supply that comes up mid-init, at step 600: the falls that then change the dark garbage, and classic's steps. */
const LATE_EDGES: Edge[] = [
  [1, 1, BLANK],
  ...(
    [
      [22, 603, " /"],
      [24, 606, " / /"],
      [26, 608, " / / _"],
      [28, 611, " / / _ o"],
      [31, 614, " / / _ o  /"],
      [32, 616, " / / _ o  /o"],
      [34, 618, " / / _ o  /o o"],
      [35, 620, " / / _ o  /o oO"],
      [36, 621, " / / _ o  /o oO/"],
    ] as const
  ).map(([fall, classic, text]): Edge => [eFall(fall), classic, view(text, false)]),
];
/** A powered LCD whose lines decode nothing, or one that never gets to hear. */
const SILENT: Edge[] = [[1, 1, BLANK]];

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}

const board = (id: string, kind: Board, hex = HEX): Part => ({ id, kind, pins: boardPins(kind).map((p) => ({ id: p })), params: { vcc: 5, hex, usb_power: 1 } }) as Part;
const LCD_PINS = ["vss", "vdd", "v0", "rs", "rw", "e", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"];
const lcd = (id = "LCD1"): Part => ({ id, kind: "hd44780", catalogUid: "hd44780-lcd", pins: LCD_PINS.map((p) => ({ id: p })), params: {} }) as Part;

/**
 * hd44780_hello's corpus circuit (test/fixtures/arduino-corpus/hd44780_hello.sim.json): `bus` maps an LCD line to
 * the board pin on it (null: no wire), VDD on the board's 5V or, given `supplyV`, on a source of its own; `extra` adds
 * a resistor across 5V (a reload that changes nothing of the LCD's).
 */
function lcdCircuit(
  kind: Board,
  { bus = {} as Record<string, string | null>, supplyV = null as number | null, extra = false, hex = HEX, vssReturn = true } = {},
): SimCircuit {
  const components: Part[] = [board("U1", kind, hex), { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part, lcd()];
  const wires: Wire[] = [wire("U1", "gnd", "G", "gnd"), wire("U1", "gnd", "LCD1", "v0"), wire("U1", "gnd", "LCD1", "rw")];
  // GATE37: `vssReturn` false puts VSS on a 100 ohm resistor whose far leg is loose (no supply return).
  if (vssReturn) wires.push(wire("U1", "gnd", "LCD1", "vss"));
  else {
    components.push({ id: "RV", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 100 } } as Part);
    wires.push(wire("LCD1", "vss", "RV", "a"));
  }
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
  /** W4AVR-42: what `runBoth`'s `also` reads besides LCD1 (another LCD's display, a servo's decode), as JSON. */
  also: string;
}

interface Run {
  classic: Frame[];
  core: Frame[];
  edits: number[];
}

/** What a frame reads besides LCD1 (W4AVR-42): `lcd:<id>` that LCD's display, `servo:<id>` that servo's pulse and target. */
function readAlso(engine: SimEngine | CoreEngine, also: readonly string[]): string {
  return JSON.stringify(
    also.map((key) => {
      const [what, id] = key.split(":") as [string, string];
      if (what === "lcd") return engine.getDisplayState()[id];
      const s = engine.getServoState(id);
      return s && { pulseMs: s.pulseMs, targetAngle: s.targetAngle, powered: s.powered };
    }),
  );
}

/** Steps both engines to `seconds`; `edits` reloads both with a new circuit at a step. */
function runBoth(circuit: SimCircuit, seconds: number, edits: { at: number; circuit: SimCircuit }[] = [], also: readonly string[] = []): Run {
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
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() }, display: JSON.stringify(classic.getDisplayState().LCD1), also: readAlso(classic, also) });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() }, display: JSON.stringify(core.getDisplayState().LCD1), also: readAlso(core, also) });
  }
  core.dispose();
  return out;
}

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

/**
 * The display (with `also`, `[display, also]`) changes on `edges`' steps on each engine; then core frame `k` against
 * classic's `k + 1`, off the pair an edit straddles: W0 off a net a level apart. With no `edges`, the display and
 * `also` are held equal on every such pair instead.
 */
function expectAligned(run: Run, edges?: Edge[]): void {
  const record = (f: Frame): string => (f.also === "[]" ? f.display : `[${f.display},${f.also}]`);
  if (edges) expectEdges(run.classic.map(record), run.core.map(record), edges);
  const displays: string[] = [];
  let [v, i, compared, where] = [0, 0, 0, ""];
  for (let k = 0; k + 1 < run.core.length; k++) {
    const c = run.classic[k + 1]!;
    const o = run.core[k]!;
    // An edit lands on both engines at the same step, so the pair that straddles it is not the board's lag: skipped.
    if (run.edits.includes(k + 2) || run.edits.includes(k + 1)) continue;
    if (!edges && o.display !== c.display) displays.push(`frame ${k}: core ${o.display} classic ${c.display}`);
    if (!edges && o.also !== c.also) displays.push(`frame ${k}: also core ${o.also} classic ${c.also}`);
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
      expectAligned(run, helloEdges());
    });

    it(`${kind}: miswired (E on a pin the sketch never drives; RS and D4 swapped), the same display as classic`, () => {
      const run = runBoth(lcdCircuit(kind, { bus: { e: "d10" } }), 0.15);
      expect(shown(run.classic.at(-1)!)).toEqual(DARK);
      expectAligned(run, SILENT);
      const swapped = runBoth(lcdCircuit(kind, { bus: { rs: "d4", d4: "d8" } }), 0.15);
      expect(shown(swapped.classic.at(-1)!)).not.toEqual(HELLO);
      expectAligned(swapped, [
        [1, 1, BLANK],
        [eFall(0), 502, view("/", false)],
        [eFall(1), 553, view("//", false)],
        [eFall(2), 556, view("///", false)],
        [eFall(7), 564, view("///")],
      ]);
    });
  }

  it("power loss: below its window the LCD hears nothing, shows dark and draws nothing; below 1.5 V it forgets its DDRAM and comes back blank and off, as classic", () => {
    // Powered at 4 V (below 4.5) through the start of the sketch's init: nothing decoded. 5 V at step 600, mid-init: the
    // rest of the init lands out of step (a nibble short), so the LCD shows garbage, dark, on both engines alike.
    const late = runBoth(lcdCircuit("arduino_uno", { supplyV: 4 }), 0.15, [{ at: 600, circuit: lcdCircuit("arduino_uno", { supplyV: 5 }) }]);
    expect(shown(late.classic[500]!)).toEqual(DARK);
    expect(late.classic[500]!.elementI.LCD1).toBe(0);
    expect(shown(late.classic.at(-1)!)).not.toEqual(HELLO);
    expect(shown(late.classic.at(-1)!)).not.toEqual(DARK);
    expectAligned(late, LATE_EDGES);
    // Printed at 5 V, then an outage to 0 V and a return. MEMLOSS1 (ruling A, classic 8f120b00): below its forget level
    // (1.5 V) the controller goes back to power-on (DDRAM blank, display off), and the sketch prints only once, so the
    // return shows it blank and off on both.
    const outage = runBoth(lcdCircuit("arduino_uno", { supplyV: 5 }), 0.15, [
      { at: 1200, circuit: lcdCircuit("arduino_uno", { supplyV: 0 }) },
      { at: 1400, circuit: lcdCircuit("arduino_uno", { supplyV: 5 }) },
    ]);
    expect(shown(outage.classic[1100]!)).toEqual(HELLO);
    expect(shown(outage.classic[1300]!)).toEqual(DARK);
    expect(shown(outage.core[1300]!)).toEqual(DARK);
    expect(shown(outage.classic.at(-1)!)).toEqual(DARK);
    expect(shown(outage.core.at(-1)!)).toEqual(DARK);
    // AVRCYC3: the core prints at the manual-timed steps and classic at its recorded ones, so the record is held to
    // those (each side its own) rather than frame for frame; the outage lands on both at its edit step.
    expectAligned(outage, [...helloEdges(), [1200, 1200, BLANK]]);
  });

  it("GATE37: VSS with no supply return (a loose resistor leg): the LCD reads unpowered and stays dark on both, W0 elsewhere", () => {
    // Classic's _noSupplyReturnIds: VDD on 5V, VSS only on a resistor with a loose far leg, so the LCD waits for a
    // return, joins no section and reads unpowered (suppliesConnected false): it decodes nothing and draws nothing.
    const run = runBoth(lcdCircuit("arduino_uno", { vssReturn: false }), 0.15);
    expect(shown(run.classic.at(-1)!)).toEqual(DARK);
    expect(shown(run.core.at(-1)!)).toEqual(DARK);
    expect(run.classic.at(-1)!.elementI.LCD1 ?? 0).toBe(0);
    expectAligned(run, SILENT);
  });

  it("the controller is carried across a reload (a resistor added after the text), as classic", () => {
    const run = runBoth(lcdCircuit("arduino_nano"), 0.15, [{ at: 1000, circuit: lcdCircuit("arduino_nano", { extra: true }) }]);
    expect(shown(run.classic[1100]!)).toEqual(HELLO);
    expect(shown(run.core[1100]!)).toEqual(HELLO);
    expectAligned(run, helloEdges());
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

// ── W4AVR-42: hand assembly (ATmega328P), as test/sim/engine/mcu-display-replay.test.ts's ─────────────────────────
const DDRB = 0x04;
const PORTB = 0x05;
const DDRD = 0x0a;
const PORTD = 0x0b;
const avr = {
  ldi: (d: number, k: number) => 0xe000 | ((k & 0xf0) << 4) | ((d - 16) << 4) | (k & 0x0f),
  out: (a: number, r: number) => 0xb800 | ((a & 0x30) << 5) | (r << 4) | (a & 0x0f),
  sbi: (a: number, b: number) => 0x9a00 | (a << 3) | b,
  cbi: (a: number, b: number) => 0x9800 | (a << 3) | b,
  sbiw: (d: 24, k: number) => 0x9700 | ((k & 0x30) << 2) | (((d - 24) >> 1) << 4) | (k & 0x0f),
  brne: (k: number) => 0xf401 | ((k & 0x7f) << 3),
  halt: 0xcfff,
};

/** Intel HEX for a list of 16-bit program words, from address 0. */
function intelHex(words: number[]): string {
  const bytes = words.flatMap((word) => [word & 0xff, (word >> 8) & 0xff]);
  const lines: string[] = [];
  for (let at = 0; at < bytes.length; at += 16) {
    const data = bytes.slice(at, at + 16);
    const record = [data.length, (at >> 8) & 0xff, at & 0xff, 0x00, ...data];
    const checksum = -record.reduce((sum, b) => sum + b, 0) & 0xff;
    lines.push(":" + [...record, checksum].map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(""));
  }
  lines.push(":00000001FF");
  return lines.join("\n") + "\n";
}

/** A busy loop of `passes` x 4 cycles (r24:r25). */
const delay = (passes: number): number[] => [avr.ldi(24, passes & 0xff), avr.ldi(25, passes >> 8), avr.sbiw(24, 1), avr.brne(-2)];

/** The 8-bit bus EIGHT_BIT wires: LCD D0-D5 on D2-D7 (PD2-PD7), D6-D7 on D8-D9 (PB0-PB1), RS on D10 (PB2), E on D11 (PB3). */
const EIGHT_BIT = { rs: "d10", e: "d11", d0: "d2", d1: "d3", d2: "d4", d3: "d5", d4: "d6", d5: "d7", d6: "d8", d7: "d9" };

/**
 * An 8-bit-mode writer: a 1 ms wait (sampled steps on classic), then function set 8-bit two-line (0x38), display on
 * (0x0C), clear (0x01), entry increment (0x06), and "8BIT", each byte strobed on E with 50 us after it. `pullUpD0`
 * leaves LCD D0's pin (D2) as INPUT_PULLUP the whole run (its PORTD bit set, its DDRD bit clear).
 */
function eightBitHex(pullUpD0: boolean): string {
  const pu = pullUpD0 ? 0x04 : 0;
  const words = [avr.ldi(16, pullUpD0 ? 0xf8 : 0xfc), avr.out(DDRD, 16), avr.ldi(16, pu), avr.out(PORTD, 16), avr.ldi(16, 0x0f), avr.out(DDRB, 16), ...delay(4000)];
  const bytes: Array<[number, number]> = [[0x38, 0], [0x0c, 0], [0x01, 0], [0x06, 0], ...[..."8BIT"].map((ch): [number, number] => [ch.charCodeAt(0), 1])];
  for (const [b, rs] of bytes) {
    words.push(avr.ldi(16, ((b << 2) & 0xfc) | pu), avr.out(PORTD, 16), avr.ldi(17, ((b >> 6) & 3) | (rs << 2)), avr.out(PORTB, 17));
    words.push(avr.sbi(PORTB, 3), avr.cbi(PORTB, 3), ...delay(200));
  }
  words.push(avr.halt);
  return intelHex(words);
}

/** The hand-assembled writers' changes: E is D11 (PB3), strobe `n` from 0; the steps are inside classic's 16. */
function strobeEdges(hex: string, changesAt: Array<[strobe: number, classic: number, text: string, on: boolean]>): Edge[] {
  const drives = traceDrives(hex, 0.008);
  return [[1, 1, BLANK], ...changesAt.map(([n, classic, text, on]): Edge => [physicalStep(drives("B3", "fall", n)), classic, view(text, on)])];
}
const eightBitEdges = (pullUpD0: boolean, two: string, four: string): Edge[] =>
  strobeEdges(eightBitHex(pullUpD0), [[1, 10, "", true], [5, 12, two, true], [7, 13, four, true]]);
const fourBitEdges = (): Edge[] => strobeEdges(fourBitOpenLowHex(), [[0, 10, "O", false], [3, 11, "O", true], [5, 12, "OK", true]]);

describe("W4AVR-42: the HD44780's lines and reload carry, and the cases the port lacked, core vs classic", () => {
  it("8-bit mode: the full byte from D0-D7 on every strobe, as classic", () => {
    const run = runBoth(lcdCircuit("arduino_uno", { bus: EIGHT_BIT, hex: eightBitHex(false) }), 0.01);
    expect(shown(run.classic.at(-1)!)).toEqual({ ...HELLO, lines: ["8BIT" + " ".repeat(12), " ".repeat(16)] });
    expectAligned(run, eightBitEdges(false, "8B", "8BIT"));
  });

  it("a data line the sketch leaves INPUT_PULLUP reads its pulled-up volts, as classic's sampled read (not LOW)", () => {
    const run = runBoth(lcdCircuit("arduino_uno", { bus: EIGHT_BIT, hex: eightBitHex(true) }), 0.01);
    // Classic latches D0 HIGH on every byte: "8BIT" shows as "9CIU".
    expect((shown(run.classic.at(-1)!) as { lines: string[] }).lines[0]).toBe("9CIU" + " ".repeat(12));
    expectAligned(run, eightBitEdges(true, "9C", "9CIU"));
  });

  for (const rail of ["gnd", "5v"] as const) {
    it(`D0-D3 tied to the board's ${rail.toUpperCase()} in 4-bit use run (held at the rail), as classic`, () => {
      const c = lcdCircuit("arduino_uno");
      for (const d of ["d0", "d1", "d2", "d3"]) c.wires.push(wire("U1", rail, "LCD1", d));
      const run = runBoth(c, 0.15);
      expect(shown(run.classic.at(-1)!)).toEqual(HELLO);
      expectAligned(run, helloEdges());
    });
  }

  it("E moved to another pin across a reload keeps the controller (classic keys it by component id)", () => {
    const run = runBoth(lcdCircuit("arduino_uno"), 0.2, [{ at: 1500, circuit: lcdCircuit("arduino_uno", { bus: { e: "d10" } }) }]);
    expect(shown(run.classic.at(-1)!)).toEqual(HELLO);
    expectAligned(run, helloEdges());
  });

  /** Two LCDs on one bus: LCD1 on the board's 5V, LCD2 on a source at `lcd2V`, listed first when `lcd2First`. */
  function twoLcds(lcd2V: number, lcd2First = false): SimCircuit {
    const c = lcdCircuit("arduino_uno");
    const second = lcd("LCD2");
    if (lcd2First) c.components.splice(2, 0, second);
    else c.components.push(second);
    c.components.push({ id: "VS2", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: lcd2V } } as Part);
    c.wires.push(wire("VS2", "pos", "LCD2", "vdd"), wire("VS2", "neg", "U1", "gnd"), wire("U1", "gnd", "LCD2", "vss"), wire("U1", "gnd", "LCD2", "v0"), wire("U1", "gnd", "LCD2", "rw"));
    for (const [line, pin] of Object.entries({ rs: "d8", e: "d9", d4: "d4", d5: "d5", d6: "d6", d7: "d7" })) c.wires.push(wire("U1", pin, "LCD2", line));
    return c;
  }

  it("two LCDs on one board's bus both decode it, as classic", () => {
    const run = runBoth(twoLcds(5), 0.15, [], ["lcd:LCD2"]);
    expect(shown(run.classic.at(-1)!)).toEqual(HELLO);
    expect(JSON.parse(run.classic.at(-1)!.also)).toEqual([HELLO]);
    expectAligned(run, helloEdges(CLASSIC_HELLO, (n) => { const d = n < 0 ? BLANK : view("Hello, World!".slice(0, n)); return [d, [d]]; }));
  });

  it("two LCDs on one E never trade controllers across a reload that reorders them, as classic", () => {
    // LCD2 is unpowered (0 V) through the text, so it holds an empty controller; the reload lists it first.
    const run = runBoth(twoLcds(0), 0.2, [{ at: 1500, circuit: twoLcds(0, true) }], ["lcd:LCD2"]);
    expect(shown(run.classic.at(-1)!)).toEqual(HELLO);
    const darkSecond = helloEdges(CLASSIC_HELLO, (n) => [n < 0 ? BLANK : view("Hello, World!".slice(0, n)), [BLANK]]);
    expectAligned(run, darkSecond);
    // Back up, LCD2 shows what it decoded while dark: nothing (classic's own state for it).
    const powered = runBoth(twoLcds(0), 0.2, [{ at: 1500, circuit: twoLcds(0, true) }, { at: 1800, circuit: twoLcds(5, true) }], ["lcd:LCD2"]);
    expect(shown(powered.classic.at(-1)!)).toEqual(HELLO);
    expectAligned(powered, darkSecond);
  });

  it("an LCD and a servo on one board (the servo's SIG on the LCD's D4) decode alike, as classic", () => {
    const c = lcdCircuit("arduino_uno");
    // movingCurrent 0: the moving load is the idle one, so the shaft's moves change no net (W0 holds on every pair).
    c.components.push({ id: "SV1", kind: "servo", pins: [{ id: "sig" }, { id: "vplus" }, { id: "gnd" }], params: { idleR: 330, movingCurrent: 0 } } as Part);
    c.wires.push(wire("U1", "d4", "SV1", "sig"), wire("U1", "5v", "SV1", "vplus"), wire("U1", "gnd", "SV1", "gnd"));
    const run = runBoth(c, 0.15, [], ["servo:SV1"]);
    expect(shown(run.classic.at(-1)!)).toEqual(HELLO);
    expect(JSON.parse(run.classic.at(-1)!.also)[0].powered).toBe(true);
    // The servo reads D4 (PD4). Its pull-up holds it HIGH through the start-up, so the first fall reads as the longest
    // pulse; D4's fall 2 is the first one short enough to read as the shortest. Classic watches this board's pins: no
    // step of its own is late.
    // AVRCYC3: the core's column is the manual-timed trace, classic's the same sketch on avr8js's own timing.
    const d4Fall = physicalStep(DRIVES("D4", "fall", 2));
    const d4FallClassic = physicalStep(CLASSIC_DRIVES("D4", "fall", 2));
    const sv = (n: number, pulseMs: number, targetAngle: number) => [n < 0 ? BLANK : view("Hello, World!".slice(0, n)), [{ pulseMs, targetAngle, powered: true }]];
    const before = helloEdges(HELLO_FALLS.map(eFallClassic), (n) => sv(n, 2, 180)).filter(([core]) => core < d4Fall);
    const after = HELLO_FALLS.flatMap((fall, n): Edge[] => (eFall(fall) > d4Fall ? [[eFall(fall), eFallClassic(fall), sv(SHOWN[n]!, 1, 0)]] : []));
    const lines = SHOWN[before.length - 2]!;
    expectAligned(run, [...before, [d4Fall, d4FallClassic, sv(lines, 1, 0)], ...after]);
  });
});

// ── EDGEIC6c: the pull-up MOS on DB0-DB7, RS and R/W (HD44780U ADE-207-272(Z) Rev 0.0: -Ip 50/125/250 uA min/typ/max
// at VCC = 5 V, DC characteristics p.51; 10/50/120 uA at VCC = 3 V, p.48; E has none, note 5's pin circuits, p.54) ──

/** The 4-bit bus FOUR_BIT wires: LCD D4-D5 on D6-D7 (PD6-PD7), D6-D7 on D8-D9 (PB0-PB1), RS on D10 (PB2), E on D11 (PB3); D0-D3 open. */
const FOUR_BIT = { rs: "d10", e: "d11", d4: "d6", d5: "d7", d6: "d8", d7: "d9" };

/**
 * After a 1 ms wait, two 8-bit-mode strobes of the upper nibble alone (the LCD powers up in 8-bit mode, D0-D3 open):
 * RS=1 nibble 4, then RS=0 nibble 2 (function set); then, in 4-bit mode, display on (0x0C) and 'K' (0x4B); then every
 * line LOW and a halt. The real part latches D0-D3 HIGH on the 8-bit strobes (its pull-ups): 0x4F 'O', then 0x2F.
 */
function fourBitOpenLowHex(): string {
  const words = [avr.ldi(16, 0xc0), avr.out(DDRD, 16), avr.ldi(16, 0x0f), avr.out(DDRB, 16), ...delay(4000)];
  const nibbles: Array<[number, number]> = [[4, 1], [2, 0], [0x0, 0], [0xc, 0], [0x4, 1], [0xb, 1]];
  for (const [n, rs] of nibbles) {
    words.push(avr.ldi(16, (n & 3) << 6), avr.out(PORTD, 16), avr.ldi(17, ((n >> 2) & 3) | (rs << 2)), avr.out(PORTB, 17));
    words.push(avr.sbi(PORTB, 3), avr.cbi(PORTB, 3), ...delay(200));
  }
  words.push(avr.ldi(16, 0), avr.out(PORTD, 16), avr.out(PORTB, 16), avr.halt);
  return intelHex(words);
}

/** The typical pull-up current at `vcc` (3 V: 50 uA, 5 V: 125 uA, linear between, held outside). */
const typPullupA = (vcc: number): number => (vcc <= 3 ? 50e-6 : vcc >= 5 ? 125e-6 : 50e-6 + ((vcc - 3) * 75e-6) / 2);

function netOf(circuit: SimCircuit, pin: string): string {
  const probe = new SimEngine();
  probe.load(circuit);
  return probe.nets.find((n) => n.pins.some(([id, p]) => id === "LCD1" && p === pin))!.id;
}

describe("EDGEIC6c: the HD44780's input pull-ups, core vs classic", () => {
  it("a 4-bit wiring's open D0-D3 read HIGH: its 8-bit strobes latch 0x4F, then function set 0x2F, as the real part", () => {
    const c = lcdCircuit("arduino_uno", { bus: FOUR_BIT, hex: fourBitOpenLowHex() });
    const run = runBoth(c, 0.01);
    expect(shown(run.classic.at(-1)!)).toEqual({ ...HELLO, lines: ["OK" + " ".repeat(14), " ".repeat(16)] });
    expectAligned(run, fourBitEdges());
  });

  it("a line the board drives LOW sinks the pull-up current through its pin; R/W on GND draws it too", () => {
    const c = lcdCircuit("arduino_uno", { bus: FOUR_BIT, hex: fourBitOpenLowHex() });
    const [d4, vdd] = [netOf(c, "d4"), netOf(c, "vdd")];
    const run = runBoth(c, 0.01);
    for (const f of [run.classic.at(-1)!, run.core.at(-1)!]) {
      const vcc = f.netV[vdd]!;
      const r = vcc / typPullupA(vcc);
      // The board's LOW is 50 ohm to its GND: the pull-up (r from VDD) divides VDD across the two.
      expect(f.netV[d4]! / (vcc * (50 / (50 + r))), "V(d4) / its divider").toBeCloseTo(1, 3);
      // The LCD's supply current: its 200 ohm load, the five lines driven LOW (RS, D4-D7) and R/W on GND.
      const pulls = (5 * (vcc - f.netV[d4]!) + vcc) / r;
      expect((f.elementI.LCD1! - vcc / 200) / pulls, "I(LCD1) past its 200 ohm / the six pull-ups").toBeCloseTo(1, 3);
    }
    expectAligned(run, fourBitEdges());
  });

  it("a line on the datum with the LCD's VSS off it still draws its pull-up, from VDD to the datum, as classic", () => {
    // The corpus wiring with the LCD's VSS lifted to a 0.3 V source (its neg on the datum): R/W stays on the datum, so
    // its pull-up is a resistor from VDD across to the datum, beside the LCD's 200 ohm VDD-VSS load.
    const base = lcdCircuit("arduino_uno", { bus: FOUR_BIT, hex: fourBitOpenLowHex() });
    const vb = { id: "VB", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 0.3 } } as Part;
    const c = {
      components: [...base.components, vb],
      wires: [...base.wires.filter((w) => !(w.to_component === "LCD1" && w.to_pin === "vss")), wire("VB", "pos", "LCD1", "vss"), wire("VB", "neg", "U1", "gnd")],
    } as SimCircuit;
    const run = runBoth(c, 0.005);
    // The R/W pull-up (5 V over 40 kohm) is in classic's current out of the lifted VSS source's partner, the supply.
    for (const f of [run.classic.at(-1)!, run.core.at(-1)!]) expect(f.elementI.LCD1!, "the LCD's supply current").toBeGreaterThan(4.4 / 200);
    // The R/W pull-up (5 V over 40 kohm) is a current the datum-side source carries: it is in classic's I(VB), and the core's.
    expect(run.core.at(-1)!.elementI.VB! - run.classic.at(-1)!.elementI.VB!, "core's I(VB) past classic's").toBeCloseTo(0, 6);
    expectAligned(run, fourBitEdges());
  });
});
