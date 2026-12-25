/**
 * W4AVR-34 (W4-AVR phase 4b, part 3): an SSD1306 OLED on a board's I2C bus, core against classic (compile/boards.ts
 * `compileSsd1306Kind`, core/src/devices/ics.rs `Family::Part` with its lit load, `update_parts`/`switch_part_loads`,
 * `BoardHost::give_ssd1306`, CoreEngine `getDisplayState`). The sketch is classic's own fixture (adafruit_ssd1306.ino:
 * Adafruit_SSD1306's `begin()` at 0x3c, a border, a block, "de:volt" and a pixel), run on the Uno and the Nano. Then
 * the multi-board gap W4AVR-30 and W4AVR-33 left: a part on two boards' buses (or a DHT's DATA on two boards' pins)
 * is on every one of them, as classic routes it. Both engines step 1 ms; the core's frame `i` is held against
 * classic's `i + 1` (a board edge shows one step late on classic), frames where a net sits a logic level apart in that
 * pair skipped. Voltages to W0 (100 uV + 1e-3 |v|), currents 1 nA + 1e-3 |i|.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { setAvr8Module } from "../../src/sim/engine/arduino.js";
import { loadOn, retimedAvr8, stockAvr8 } from "./avr-manual-time.js";
import type { DisplayInfo } from "../../src/sim/messages.js";

const H = 1e-3;
const hexOf = (name: string) => readFileSync(join(__dirname, `../sim/engine/__fixtures__/${name}.hex`), "utf8");

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}

const board = (id: string, kind: Board, hex: string): Part => ({ id, kind, pins: boardPins(kind).map((p) => ({ id: p })), params: { vcc: 5, hex: hexOf(hex), usb_power: 1 } }) as Part;

// GATE37B: `gndReturn` false puts the panel's GND on a 100 ohm resistor whose far leg is loose (no supply return).
function oledCircuit(kind: Board, { sda = "a4", vcc = "5v" as string | null, params = {} as Record<string, unknown>, gndReturn = true } = {}): SimCircuit {
  return {
    components: [
      board("U1", kind, "adafruit_ssd1306"),
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      { id: "O1", kind: "ssd1306", pins: [{ id: "gnd" }, { id: "vcc" }, { id: "scl" }, { id: "sda" }], params } as Part,
      ...(gndReturn ? [] : [{ id: "RG", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 100 } } as Part]),
    ],
    wires: [wire("U1", "gnd", "G", "gnd"), gndReturn ? wire("U1", "gnd", "O1", "gnd") : wire("O1", "gnd", "RG", "a"), ...(vcc ? [wire("U1", vcc, "O1", "vcc")] : []), wire("U1", "a5", "O1", "scl"), wire("U1", sda, "O1", "sda")],
  } as SimCircuit;
}

interface Frame {
  netV: Record<string, number>;
  elementI: Record<string, number>;
}

type BusEvent = Record<string, unknown> & { t: number };

interface Run {
  classic: Frame[];
  core: Frame[];
  classicSerial: Record<string, string>;
  coreSerial: Record<string, string>;
  classicBus: BusEvent[];
  coreBus: BusEvent[];
  classicDisplay: Record<string, DisplayInfo>[];
  coreDisplay: Record<string, DisplayInfo>[];
  /** The steps an edit reloaded both engines at. */
  edits: number[];
  /** Classic on avr8js's own timing (AVRCYC3): the same traffic and frame, only at its own cycles. */
  stockSerial: Record<string, string>;
  stockBus: BusEvent[];
  stockDisplay: Record<string, DisplayInfo>[];
}

/** Steps both engines to `seconds`; `edits` reloads both with a new circuit at a step. */
function runBoth(circuit: SimCircuit, seconds: number, edits: { at: number; circuit: SimCircuit }[] = [], displayEvery = 50): Run {
  // `classic` runs avr8js on the manual's cycle counts (avr-manual-time.ts), the core's timing; `stock` is classic as
  // shipped, held to the same bytes, frame and serial text at its own cycles.
  const classic = new SimEngine();
  classic.load(circuit);
  const stock = new SimEngine();
  loadOn(stock, circuit, stockAvr8);
  const core = new CoreEngine();
  core.load(circuit);
  const out: Run = { classic: [], core: [], classicSerial: {}, coreSerial: {}, classicBus: [], coreBus: [], classicDisplay: [], coreDisplay: [], edits: edits.map((e) => e.at), stockSerial: {}, stockBus: [], stockDisplay: [] };
  const steps = Math.round(seconds / H);
  const add = (into: Record<string, string>, from: Record<string, string>) => {
    for (const [id, text] of Object.entries(from)) into[id] = (into[id] ?? "") + text;
  };
  // EDGEIC5: both engines run a board's first cycle AVR_START_UP_S after the load. The steps and the edits are the
  // sketch's own time, after an unrecorded lead of whole steps that covers the start-up.
  const lead = Math.ceil(AVR_START_UP_S / H);
  for (let i = 1; i <= lead; i++) {
    classic.step(H);
    stock.step(H);
    core.advance(i * H);
  }
  for (let i = 1; i <= steps; i++) {
    for (const e of edits) {
      if (e.at === i) {
        classic.load(e.circuit);
        loadOn(stock, e.circuit, stockAvr8);
        core.load(e.circuit);
      }
    }
    classic.step(H);
    stock.step(H);
    add(out.stockSerial, stock.drainSerialOutput());
    for (const [id, events] of Object.entries(stock.drainMcuBusEvents())) out.stockBus.push(...(events as BusEvent[]).filter((e) => e.bus === "i2c").map((e) => ({ ...e, board: id })));
    core.advance((lead + i) * H);
    add(out.classicSerial, classic.drainSerialOutput());
    add(out.coreSerial, core.drainSerialOutput());
    for (const [id, events] of Object.entries(classic.drainMcuBusEvents())) out.classicBus.push(...(events as BusEvent[]).filter((e) => e.bus === "i2c").map((e) => ({ ...e, board: id })));
    for (const [id, events] of Object.entries(core.drainMcuBusEvents())) out.coreBus.push(...(events as BusEvent[]).filter((e) => e.bus === "i2c").map((e) => ({ ...e, board: id })));
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() } });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() } });
    if (i % displayEvery === 0 || i === steps) {
      out.classicDisplay.push(structuredClone(classic.getDisplayState()));
      out.stockDisplay.push(structuredClone(stock.getDisplayState()));
      out.coreDisplay.push(core.getDisplayState());
    }
  }
  return out;
}

const lines = (out: string | undefined) => (out ?? "").split(/\r?\n/).filter((l) => l.length > 0);
/** A bus event without its time, keys sorted (boards-serial.test.ts). */
const key = (e: object) => JSON.stringify(Object.fromEntries(Object.entries(e).filter(([k]) => k !== "t").sort(([a], [b]) => a.localeCompare(b))));

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

/**
 * The worst W0 ratios, core frame `k` against classic's `k + 1`, frames with a net a logic level apart skipped, and
 * the pair that straddles an edit (core's last frame before it against classic's first after it).
 */
function worstAligned(run: Run): { v: number; i: number; where: string } {
  let [v, i, where] = [0, 0, ""];
  for (let k = 0; k + 1 < run.core.length; k++) {
    const c = run.classic[k + 1]!;
    const o = run.core[k]!;
    if (run.edits.includes(k + 2)) continue;
    if (Object.entries(c.netV).some(([net, want]) => Math.abs(o.netV[net]! - want) > 1)) continue;
    for (const [net, want] of Object.entries(c.netV)) {
      const r = w0V(o.netV[net]!, want);
      if (r > v) [v, where] = [r, `${where} | frame ${k} net ${net}: core ${o.netV[net]} classic ${want}`];
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      const r = w0I(o.elementI[id]!, want);
      if (r > i) [i, where] = [r, `${where} | frame ${k} I(${id}): core ${o.elementI[id]} classic ${want}`];
    }
  }
  return { v, i, where };
}

/** A bus event's content: its fields without the time or the cycle. */
const content = (e: object) => JSON.stringify(Object.fromEntries(Object.entries(e).filter(([k]) => k !== "t" && k !== "cycle").sort(([a], [b]) => a.localeCompare(b))));

function expectSameBus(run: Run): void {
  expect(run.coreBus.map(key)).toEqual(run.classicBus.map(key));
  // Classic as shipped sends the same bytes; only their cycles differ (by the manual's counts, asserted above).
  expect(run.coreBus.map(content)).toEqual(run.stockBus.map(content));
  expect(run.coreSerial).toEqual(run.stockSerial);
  for (let k = 0; k < run.coreBus.length; k++) expect(Math.abs(run.coreBus[k]!.t - run.classicBus[k]!.t), `event ${k}`).toBeLessThan(1e-9);
}

function expectW0(run: Run): void {
  const w = worstAligned(run);
  expect(w.v, w.where).toBeLessThanOrEqual(1);
  expect(w.i, w.where).toBeLessThanOrEqual(1);
}

/** Every sampled display report the same on both engines (classic's at the same engine time). */
function expectSameDisplays(run: Run): void {
  expect(run.coreDisplay.length).toBe(run.classicDisplay.length);
  run.classicDisplay.forEach((want, k) => expect(run.coreDisplay[k], `display sample ${k}`).toEqual(want));
  expect(run.coreDisplay.at(-1), "classic as shipped: the last frame").toEqual(run.stockDisplay.at(-1));
}

const lit = (d: DisplayInfo | undefined, x: number, y: number) => (d?.kind === "ssd1306" ? (d.pixels[y * 16 + (x >> 3)]! >> (7 - (x & 7))) & 1 : -1);

beforeAll(async () => {
  setAvr8Module(retimedAvr8);
  await initCore();
});

describe("SSD1306 on a board's I2C bus, core vs classic (W4AVR-34)", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: Adafruit_SSD1306 draws classic's frame; the bus traffic, levels and lit supply current match`, () => {
      const run = runBoth(oledCircuit(kind), 0.4);
      const shown = run.classicDisplay.at(-1)!.O1;
      expect(shown).toMatchObject({ kind: "ssd1306", on: true });
      expect(lit(shown, 0, 0) + lit(shown, 110, 50) + lit(shown, 64, 32)).toBe(3);
      expectSameDisplays(run);
      expect(run.coreBus.some((e) => e.kind === "address" && e.address === 0x3c && e.ack === true)).toBe(true);
      expectSameBus(run);
      expectW0(run);
      // Lit, the panel's 250 ohm (about 20 mA); classic oled.ts `loadOhms`.
      expect(run.core.at(-2)!.elementI.O1).toBeGreaterThan(0.015);
    });

    it(`${kind}: with SDA on another pin, or VCC unwired, the panel stays dark and asleep, as on classic`, () => {
      for (const c of [oledCircuit(kind, { sda: "d2" }), oledCircuit(kind, { vcc: null })]) {
        const run = runBoth(c, 0.2);
        expect(run.classicDisplay.at(-1)!.O1).toMatchObject({ kind: "ssd1306", on: false });
        expectSameDisplays(run);
        expectSameBus(run);
        expectW0(run);
        // Miswired it draws the asleep 500 kohm's 10 uA; unsupplied, nothing.
        expect(run.core.at(-2)!.elementI.O1).toBeLessThan(2e-5);
      }
    });
  }

  it("GND with no supply return (a loose 100 ohm leg): the panel reads unpowered, dark and asleep, on both engines (GATE37B)", () => {
    for (const kind of ["arduino_uno", "arduino_nano"] as const) {
      const run = runBoth(oledCircuit(kind, { gndReturn: false }), 0.4);
      expect(run.classicDisplay.at(-1)!.O1, `${kind} classic`).toMatchObject({ kind: "ssd1306", on: false });
      expectSameDisplays(run);
      expectSameBus(run);
      expectW0(run);
      expect(run.core.at(-2)!.elementI.O1, kind).toBeLessThan(2e-5);
      // The control, GND returned, lights (the first case above).
      expect(runBoth(oledCircuit(kind), 0.4).core.at(-2)!.elementI.O1).toBeGreaterThan(0.015);
    }
  });

  it("the panel keeps its frame across a reload, and a new panel height is a new (dark) module, as classic", () => {
    const withResistor = (c: SimCircuit) => ({
      ...c,
      components: [...c.components, { id: "R1", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } } as Part],
      wires: [...c.wires, wire("U1", "5v", "R1", "a"), wire("U1", "gnd", "R1", "b")],
    }) as SimCircuit;
    const run = runBoth(oledCircuit("arduino_uno"), 0.5, [
      { at: 300, circuit: withResistor(oledCircuit("arduino_uno")) },
      { at: 400, circuit: withResistor(oledCircuit("arduino_uno", { params: { height: 32 } })) },
    ]);
    const at = (k: number) => run.classicDisplay[k]!.O1;
    // Samples every 50 steps: 5 is step 300 (just reloaded), 6 step 350, 8 step 450 (past the height edit).
    expect(at(5)).toMatchObject({ on: true });
    expect(at(6)).toMatchObject({ on: true, height: 64 });
    expect(at(8)).toMatchObject({ on: false, height: 32 });
    expectSameDisplays(run);
    expectSameBus(run);
    expectW0(run);
  });

  it("a panel that loses its supply power-on resets: dark and asleep after it, as classic", () => {
    const make = (voltage: number) => {
      const c = oledCircuit("arduino_uno", { vcc: null });
      const vs = { id: "VS", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } } as Part;
      return { ...c, components: [...c.components, vs], wires: [...c.wires, wire("VS", "pos", "O1", "vcc"), wire("VS", "neg", "U1", "gnd")] } as SimCircuit;
    };
    const run = runBoth(make(5), 0.5, [{ at: 300, circuit: make(0) }, { at: 350, circuit: make(5) }]);
    expect(run.classicDisplay[4]!.O1).toMatchObject({ on: true });
    expect(run.classicDisplay.at(-1)!.O1).toMatchObject({ on: false });
    expect(lit(run.classicDisplay.at(-1)!.O1, 0, 0)).toBe(0);
    expectSameDisplays(run);
    expectSameBus(run);
    expectW0(run);
    expect(run.core.at(-2)!.elementI.O1).toBeLessThan(2e-5);
  });
});

/** U1 runs blink (no I2C, no DHT), U2 the part's sketch; the part's lines go to both boards' pins. */
function twoBoards(part: Part, hex: string, lines: [string, string][]): SimCircuit {
  return {
    components: [board("U1", "arduino_uno", "blink"), board("U2", "arduino_uno", hex), { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part, part],
    wires: [
      wire("U1", "gnd", "G", "gnd"),
      wire("U2", "gnd", "G", "gnd"),
      wire("U2", "gnd", part.id, "gnd"),
      wire("U2", "5v", part.id, "vcc"),
      ...lines.flatMap(([boardPin, partPin]) => [wire("U1", boardPin, part.id, partPin), wire("U2", boardPin, part.id, partPin)]),
    ],
  } as SimCircuit;
}

describe("a part on two boards is on both, as classic routes it (W4AVR-34)", () => {
  it("an SSD1306 on two boards' buses: the second board, which draws, lights it", () => {
    const run = runBoth(twoBoards({ id: "O1", kind: "ssd1306", pins: [{ id: "gnd" }, { id: "vcc" }, { id: "scl" }, { id: "sda" }], params: {} } as Part, "adafruit_ssd1306", [["a4", "sda"], ["a5", "scl"]]), 0.4);
    expect(run.classicDisplay.at(-1)!.O1).toMatchObject({ on: true });
    expectSameDisplays(run);
    expectSameBus(run);
    expectW0(run);
  });

  it("a BMP280 on two boards' buses answers the second board, which reads it", () => {
    const part = { id: "B1", kind: "bmp280", pins: [{ id: "vcc" }, { id: "gnd" }, { id: "scl" }, { id: "sda" }], params: { temperature: 21.5, pressure: 1000 } } as Part;
    const run = runBoth(twoBoards(part, "adafruit_bmp280", [["a4", "sda"], ["a5", "scl"]]), 0.4);
    expect(run.classicSerial.U2).toContain("T=21.5");
    expect(lines(run.coreSerial.U2)).toEqual(lines(run.classicSerial.U2));
    expectSameBus(run);
    expectW0(run);
  });

  it("a DHT whose DATA is on two boards' pins answers the second board, which reads it", () => {
    const part = { id: "D1", kind: "dht", pins: [{ id: "vcc" }, { id: "data" }, { id: "gnd" }], params: { variant: 22, temperature: 23.4, humidity: 45.6 } } as Part;
    const run = runBoth(twoBoards(part, "adafruit_dht22", [["d2", "data"]]), 3.2);
    expect(run.classicSerial.U2).toMatch(/23\.4/);
    expect(lines(run.coreSerial.U2)).toEqual(lines(run.classicSerial.U2));
    expectW0(run);
  });
});
