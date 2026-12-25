/**
 * W4AVR-33 (W4-AVR P4b, part 2): a BMP280 module on a board's I2C bus, core against classic (compile/boards.ts
 * `compileBmp280Kind`, core/src/devices/ics.rs `Family::Part`, `update_parts`' bus half and `BoardHost::give_bmp280`).
 * The sketch is classic's own fixture (adafruit_bmp280.ino: Adafruit_BMP280's `begin()` at 0x77, then `T=.. P=..`
 * every 100 ms, or `no BMP280`), run on the Uno and the Nano. Both engines step 1 ms; the core's frame `i` is held
 * against classic's `i + 1` (classic shows a board edge one step late, boards-classic.test.ts), frames where a net
 * sits at another logic level in that pair skipped. Voltages to W0 (100 uV + 1e-3 |v|), currents 1 nA + 1e-3 |i|.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { setAvr8Module } from "../../src/sim/engine/arduino.js";
import { loadOn, retimedAvr8, stockAvr8 } from "./avr-manual-time.js";

const H = 1e-3;
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/adafruit_bmp280.hex"), "utf8");

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}

function bmpCircuit(kind: Board, { sda = "a4", vcc = "5v" as string | null, params = {} as Record<string, number>, gndReturn = true } = {}): SimCircuit {
  return {
    components: [
      { id: "U1", kind, pins: boardPins(kind).map((id) => ({ id })), params: { vcc: 5, hex: HEX, usb_power: 1 } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      { id: "B1", kind: "bmp280", pins: [{ id: "vcc" }, { id: "gnd" }, { id: "scl" }, { id: "sda" }], params } as Part,
      // GATE37B: `gndReturn` false puts the module's GND on a 100 ohm resistor whose far leg is loose (no supply return).
      ...(gndReturn ? [] : [{ id: "RG", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 100 } } as Part]),
    ],
    wires: [
      wire("U1", "gnd", "G", "gnd"),
      gndReturn ? wire("U1", "gnd", "B1", "gnd") : wire("B1", "gnd", "RG", "a"),
      ...(vcc ? [wire("U1", vcc, "B1", "vcc")] : []),
      wire("U1", "a5", "B1", "scl"),
      wire("U1", sda, "B1", "sda"),
    ],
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
  classicSerial: string;
  coreSerial: string;
  classicBus: BusEvent[];
  coreBus: BusEvent[];
  /** Classic on avr8js's own timing (AVRCYC3): the same traffic and serial text, only at its own cycles. */
  stockSerial: string;
  stockBus: BusEvent[];
}

/** Steps both engines to `seconds`; `edits` reloads both with a new circuit at a step. */
function runBoth(circuit: SimCircuit, seconds: number, edits: { at: number; circuit: SimCircuit }[] = []): Run {
  // `classic` runs avr8js on the manual's cycle counts (avr-manual-time.ts), the core's timing; `stock` is classic as
  // shipped, held to the same bytes and serial text at its own cycles.
  const classic = new SimEngine();
  classic.load(circuit);
  const stock = new SimEngine();
  loadOn(stock, circuit, stockAvr8);
  const core = new CoreEngine();
  core.load(circuit);
  const out: Run = { classic: [], core: [], classicSerial: "", coreSerial: "", classicBus: [], coreBus: [], stockSerial: "", stockBus: [] };
  const steps = Math.round(seconds / H);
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
    out.stockSerial += stock.drainSerialOutput().U1 ?? "";
    out.stockBus.push(...((stock.drainMcuBusEvents().U1 ?? []) as BusEvent[]).filter((e) => e.bus === "i2c"));
    core.advance(i * H);
    out.classicSerial += classic.drainSerialOutput().U1 ?? "";
    out.coreSerial += core.drainSerialOutput().U1 ?? "";
    out.classicBus.push(...((classic.drainMcuBusEvents().U1 ?? []) as BusEvent[]).filter((e) => e.bus === "i2c"));
    out.coreBus.push(...((core.drainMcuBusEvents().U1 ?? []) as BusEvent[]).filter((e) => e.bus === "i2c"));
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() } });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() } });
  }
  return out;
}

const readings = (out: string) => [...out.matchAll(/T=(-?[\d.]+) P=([\d.]+)/g)].map((m) => ({ t: Number(m[1]), p: Number(m[2]) }));
const lines = (out: string) => out.split(/\r?\n/).filter((l) => l.length > 0);
/** A bus event without its time, keys sorted (boards-serial.test.ts). */
const key = (e: object) => JSON.stringify(Object.fromEntries(Object.entries(e).filter(([k]) => k !== "t").sort(([a], [b]) => a.localeCompare(b))));

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

/** The worst W0 ratios, core frame `k` against classic's `k + 1`, frames with a net a logic level apart skipped. */
function worstAligned(run: Run): { v: number; i: number; where: string; skipped: number } {
  let [v, i, where, skipped] = [0, 0, "", 0];
  for (let k = 0; k + 1 < run.core.length; k++) {
    const c = run.classic[k + 1]!;
    const o = run.core[k]!;
    if (Object.entries(c.netV).some(([net, want]) => Math.abs(o.netV[net]! - want) > 1)) {
      skipped++;
      continue;
    }
    for (const [net, want] of Object.entries(c.netV)) {
      const r = w0V(o.netV[net]!, want);
      if (r > v) [v, where] = [r, `${where} | frame ${k} net ${net}: core ${o.netV[net]} classic ${want}`];
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      const r = w0I(o.elementI[id]!, want);
      if (r > i) [i, where] = [r, `${where} | frame ${k} I(${id}): core ${o.elementI[id]} classic ${want}`];
    }
  }
  return { v, i, where, skipped };
}

/** The same I2C traffic: every event's fields, and its time to well under a cycle. */
/** A bus event's content: its fields without the time or the cycle. */
const content = (e: object) => JSON.stringify(Object.fromEntries(Object.entries(e).filter(([k]) => k !== "t" && k !== "cycle").sort(([a], [b]) => a.localeCompare(b))));

function expectSameBus(run: Run): void {
  expect(run.coreBus.map(key)).toEqual(run.classicBus.map(key));
  // Classic as shipped sends the same bytes; only their cycles differ (by the manual's counts, asserted above).
  expect(run.coreBus.map(content)).toEqual(run.stockBus.map(content));
  expect(run.coreSerial).toEqual(run.stockSerial);
  for (let k = 0; k < run.coreBus.length; k++) expect(Math.abs(run.coreBus[k]!.t - run.classicBus[k]!.t), `event ${k}`).toBeLessThan(1e-9);
}

beforeAll(async () => {
  setAvr8Module(retimedAvr8);
  await initCore();
});

describe("BMP280 on a board's I2C bus, core vs classic (W4AVR-33)", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: Adafruit_BMP280 reads classic's temperature and pressure; the bus traffic, levels and supply current match`, () => {
      const run = runBoth(bmpCircuit(kind, { params: { temperature: -12.34, pressure: 987.65 } }), 0.5);
      const got = readings(run.classicSerial);
      expect(got.length).toBeGreaterThanOrEqual(3);
      // Past the first read (before the first x16 conversion ends), the values the params set.
      for (const { t, p } of got.slice(1)) {
        expect(t).toBe(-12.34);
        expect(Math.abs(p - 98765)).toBeLessThanOrEqual(0.5);
      }
      expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
      expect(run.coreBus.some((e) => e.kind === "address" && e.address === 0x77 && e.ack === true)).toBe(true);
      expectSameBus(run);
      const w = worstAligned(run);
      expect(w.v, w.where).toBeLessThanOrEqual(1);
      expect(w.i, w.where).toBeLessThanOrEqual(1);
      // The module's 15 kohm load on the board's 5 V rail (4.76 V on the Nano, behind its USB diode) is its own
      // current (classic bmp280.ts `updateCurrent`), held to classic's within W0 above.
      expect(run.core.at(-2)!.elementI.B1).toBeGreaterThan(3e-4);
    });

    it(`${kind}: with SDA on another pin, or VCC unwired, the sketch finds no BMP280, as on classic`, () => {
      for (const c of [bmpCircuit(kind, { sda: "d2" }), bmpCircuit(kind, { vcc: null })]) {
        const run = runBoth(c, 0.1);
        expect(run.classicSerial).toContain("no BMP280");
        expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
        expectSameBus(run);
        const w = worstAligned(run);
        expect(w.v, w.where).toBeLessThanOrEqual(1);
        expect(w.i, w.where).toBeLessThanOrEqual(1);
      }
    });
  }

  it("GND with no supply return (a loose 100 ohm leg): the module reads unpowered and the sketch finds no BMP280, on both engines (GATE37B)", () => {
    for (const kind of ["arduino_uno", "arduino_nano"] as const) {
      const run = runBoth(bmpCircuit(kind, { gndReturn: false }), 0.1);
      expect(run.classicSerial, `${kind} classic`).toContain("no BMP280");
      expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
      expectSameBus(run);
      const w = worstAligned(run);
      expect(w.v, w.where).toBeLessThanOrEqual(1);
      expect(w.i, w.where).toBeLessThanOrEqual(1);
      expect(run.core.at(-2)!.elementI.B1, kind).toBeLessThan(2e-5);
    }
  });

  it("an ambient edit carries across the reload: the sensor keeps its setup and the next conversion reads it, as classic", () => {
    const before = bmpCircuit("arduino_uno", { params: { temperature: 20, pressure: 1013.25 } });
    const after = bmpCircuit("arduino_uno", { params: { temperature: 31.5, pressure: 900 } });
    const run = runBoth(before, 0.8, [{ at: 400, circuit: after }]);
    const got = readings(run.classicSerial);
    expect(got.some((r) => r.t === 20)).toBe(true);
    expect(got.at(-1)!.t).toBe(31.5);
    expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
    expectSameBus(run);
  });

  it("a BMP280 that loses its supply power-on resets and stops answering, as classic", () => {
    // VCC from its own source, 0 V from 0.3 s to 0.5 s: the sketch's reads in the outage are NACKed, and after it the
    // sensor is back in sleep mode with its registers at reset (Adafruit's begin() is not run again).
    const make = (voltage: number) => {
      const c = bmpCircuit("arduino_uno", { vcc: null, params: { temperature: 22.5, pressure: 1000 } });
      const vs = { id: "VS", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } } as Part;
      return { ...c, components: [...c.components, vs], wires: [...c.wires, wire("VS", "pos", "B1", "vcc"), wire("VS", "neg", "U1", "gnd")] } as SimCircuit;
    };
    const run = runBoth(make(5), 0.9, [{ at: 300, circuit: make(0) }, { at: 500, circuit: make(5) }]);
    // Classic: reads in the outage NACKed; after it the reset sensor's skipped readings (80000h), not 22.5 degC.
    expect(run.classicBus.some((e) => e.kind === "address" && e.ack === false)).toBe(true);
    expect(readings(run.classicSerial).at(-1)!.t).not.toBe(22.5);
    expect(readings(run.classicSerial).some((r) => r.t === 22.5)).toBe(true);
    expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
    expectSameBus(run);
    const w = worstAligned(run);
    expect(w.v, w.where).toBeLessThanOrEqual(1);
    expect(w.i, w.where).toBeLessThanOrEqual(1);
  });
});
