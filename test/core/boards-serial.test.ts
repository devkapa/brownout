/**
 * W4AVR-24 (W4-AVR P4a): a board's serial and bus host surface on the core vs classic. The core's board runs ahead
 * of the engine; what it hands out (serial bytes, bus events with their times, the EEPROM) must be what classic's
 * lock-stepped ArduinoMcu gives at the same engine time, and typed serial input must arrive at the engine's time.
 * Fixtures are the arduino-cli builds in test/sim/engine/__fixtures__ (serial_counter: Serial.print at 9600 baud;
 * serial_echo: echo upper-cased at 115200; peripherals_ok: EEPROM.write x2, Wire, SPI, then a Serial report).
 *
 * AVRCYC3 (ruling 54): "classic" here is avr8js on the manual's cycle counts (avr-manual-time.ts: CBI 2, interrupt
 * entry 4, the SEI/RETI hold), the core's timing, so cycles, times and debug reads are held to it exactly. Classic as
 * shipped (2-cycle entry, no hold) sends the same text and bytes at its own cycles: the first test holds it to that.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { setAvr8Module, AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { classicClock, loadOn, retimedAvr8, stockAvr8 } from "./avr-manual-time.js";

const FIXTURES = join(__dirname, "../sim/engine/__fixtures__");
const hexOf = (name: string): string => readFileSync(join(FIXTURES, `${name}.hex`), "utf8");
const H = 1e-4;

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];
type Engine = SimEngine | CoreEngine;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}
const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function boardCircuit(kind: Board, hex: string, extra: Part[] = []): SimCircuit {
  return {
    components: [
      { id: "U1", kind, pins: boardPins(kind).map((id) => ({ id })), params: { vcc: 5, hex, usb_power: 1 } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      ...extra,
    ],
    wires: [wire("U1", "gnd", "G", "gnd")],
  } as SimCircuit;
}

// EDGEIC5: both engines run a board's first cycle AVR_START_UP_S after the load. Step numbers are the sketch's own,
// after an unrecorded lead of whole steps that covers the start-up (leadIn, right after the first load).
const LEAD = Math.ceil(AVR_START_UP_S / H);
const step = (e: Engine, i: number): void => (e instanceof SimEngine ? e.step(H) : e.advance((LEAD + i) * H));
function leadIn(classic: SimEngine, core: CoreEngine): void {
  for (let i = 1; i <= LEAD; i++) {
    classic.step(H);
    core.advance(i * H);
  }
}

/** Steps both engines to `to` (in steps of H from `from`), calling `at(i)` before each step. */
function runTo(engines: Engine[], from: number, to: number, at?: (i: number) => void): void {
  for (let i = from; i <= to; i++) {
    at?.(i);
    for (const e of engines) step(e, i);
  }
}

beforeAll(async () => {
  await initCore();
  setAvr8Module(retimedAvr8);
});

const BOARDS: Board[] = ["arduino_uno", "arduino_nano"];

describe("MCU board serial and bus API on the core vs classic (W4AVR-24)", () => {
  for (const kind of BOARDS) {
    it(`${kind}: Serial.print bytes, their order and times (drained every 10 ms)`, () => {
      const circuit = boardCircuit(kind, hexOf("serial_counter"));
      const classic = new SimEngine();
      classic.load(circuit);
      const core = new CoreEngine();
      core.load(circuit);
      leadIn(classic, core);
      let textClassic = "";
      let textCore = "";
      const evClassic: Array<{ cycle: number; t: number; value: number }> = [];
      const evCore: Array<{ cycle: number; t: number; value: number }> = [];
      const drain = () => {
        textClassic += classic.drainSerialOutput()["U1"] ?? "";
        textCore += core.drainSerialOutput()["U1"] ?? "";
        for (const e of classic.drainMcuBusEvents()["U1"] ?? []) if (e.bus === "uart") evClassic.push({ cycle: e.cycle, t: e.t, value: e.value });
        for (const e of core.drainMcuBusEvents()["U1"] ?? []) if (e.bus === "uart") evCore.push({ cycle: e.cycle, t: e.t, value: e.value });
        // Never ahead of the engine: every byte handed out has started by now.
        if (evCore.length > 0) expect(evCore[evCore.length - 1]!.t).toBeLessThanOrEqual(core.simTime + 1e-12);
      };
      runTo([classic, core], 1, 3000, (i) => {
        if (i % 100 === 0) drain();
      });
      drain();
      expect(textCore.length).toBeGreaterThan(200);
      // Classic's MCU lags one engine step: the core may hold at most the byte in that step that classic has not run.
      const n = Math.min(textClassic.length, textCore.length);
      expect(Math.abs(textClassic.length - textCore.length)).toBeLessThanOrEqual(1);
      expect(textCore.slice(0, n)).toBe(textClassic.slice(0, n));
      expect(textCore.startsWith("count 0\r\ncount 1\r\n")).toBe(true);
      const m = Math.min(evClassic.length, evCore.length);
      expect(m).toBeGreaterThan(200);
      for (let k = 0; k < m; k++) {
        expect(evCore[k]!.value).toBe(evClassic[k]!.value);
        expect(evCore[k]!.cycle).toBe(evClassic[k]!.cycle);
        expect(Math.abs(evCore[k]!.t - evClassic[k]!.t)).toBeLessThan(1e-12);
      }
      // The manual's counts were in play (each UDRE and timer0 entry 2 cycles longer, and pending interrupts held after
      // RETI), and classic as shipped prints the same bytes, in the same order, at its own (earlier) cycles.
      const clock = classicClock(classic, "U1");
      expect(clock.entries).toBeGreaterThan(500);
      expect(clock.holds.length).toBeGreaterThan(0);
      const stock = new SimEngine();
      loadOn(stock, circuit, stockAvr8);
      for (let i = 1; i <= LEAD + 3000; i++) stock.step(H);
      const evStock = (stock.drainMcuBusEvents()["U1"] ?? []).filter((e) => e.bus === "uart");
      expect(evStock.map((e) => (e.bus === "uart" ? e.value : -1)).slice(0, m)).toEqual(evCore.slice(0, m).map((e) => e.value));
      expect(evStock.slice(0, m).some((e, k) => e.cycle !== evCore[k]!.cycle)).toBe(true);
    });

    it(`${kind}: an echo sketch fed with writeSerialInput answers at classic's times`, () => {
      const circuit = boardCircuit(kind, hexOf("serial_echo"));
      const classic = new SimEngine();
      classic.load(circuit);
      const core = new CoreEngine();
      core.load(circuit);
      leadIn(classic, core);
      runTo([classic, core], 1, 400, (i) => {
        // Typed mid-run, twice, at instants the board has run past (it runs ahead up to 1 ms).
        if (i === 203) for (const e of [classic, core]) e.writeSerialInput("U1", "hello");
        if (i === 331) for (const e of [classic, core]) e.writeSerialInput("U1", "ab");
      });
      const busClassic = classic.drainMcuBusEvents()["U1"] ?? [];
      const busCore = core.drainMcuBusEvents()["U1"] ?? [];
      expect(core.drainSerialOutput()["U1"]).toBe("HELLOAB");
      expect(classic.drainSerialOutput()["U1"]).toBe("HELLOAB");
      const pick = (es: typeof busCore) => es.map((e) => (e.bus === "uart" ? `${e.dir}:${e.value}@${e.cycle}` : `${e.bus}`));
      expect(pick(busCore)).toEqual(pick(busClassic));
      expect(busCore.length).toBe(14);
      for (let k = 0; k < busCore.length; k++) expect(Math.abs(busCore[k]!.t - busClassic[k]!.t)).toBeLessThan(1e-12);
    });

    it(`${kind}: a busy sketch with its receiver on (W4AVR-28): typed input, its echo and debug reads at classic's cycles`, () => {
      // busy_serial: digitalWrite(13, digitalRead(3)) every pass, Serial.begin(115200) and an echo, so the board stops
      // at every PIN read and its checkpoint's log replays them. D3 is held low: a changing level is sampled at
      // classic's step boundaries but at the read's own instant on the core, which moves the loop's phase
      // (host_tests covers a changing level against a plain board).
      const circuit = boardCircuit(kind, hexOf("busy_serial"));
      circuit.wires.push(wire("U1", "d3", "G", "gnd"));
      const classic = new SimEngine();
      classic.load(circuit);
      const core = new CoreEngine();
      core.load(circuit);
      leadIn(classic, core);
      const reads: number[] = [];
      runTo([classic, core], 1, 400, (i) => {
        if (i === 203) for (const e of [classic, core]) e.writeSerialInput("U1", "hello");
        if (i === 331) for (const e of [classic, core]) e.writeSerialInput("U1", "ab");
        // A running board read at the engine's time (classic's lock-step position), not where the core's ran ahead to.
        if (i % 37 === 0 && i > 1) {
          const a = classic.mcuDebugSnapshot("U1")!;
          const b = core.mcuDebugSnapshot("U1")!;
          expect({ ...b, registers: Array.from(b.registers) }, `step ${i}`).toEqual({ ...a, registers: Array.from(a.registers) });
          expect(Array.from(core.readMcuData("U1", 0, 0x900)!), `step ${i}`).toEqual(Array.from(classic.readMcuData("U1", 0, 0x900)!));
          reads.push(i);
        }
      });
      expect(reads.length).toBeGreaterThan(9);
      expect(core.drainSerialOutput()["U1"]).toBe("helloab");
      expect(classic.drainSerialOutput()["U1"]).toBe("helloab");
      const busClassic = classic.drainMcuBusEvents()["U1"] ?? [];
      const busCore = core.drainMcuBusEvents()["U1"] ?? [];
      const pick = (es: typeof busCore) => es.map((e) => (e.bus === "uart" ? `${e.dir}:${e.value}@${e.cycle}` : `${e.bus}`));
      expect(pick(busCore)).toEqual(pick(busClassic));
      expect(busCore.length).toBe(14);
      for (let k = 0; k < busCore.length; k++) expect(Math.abs(busCore[k]!.t - busClassic[k]!.t)).toBeLessThan(1e-12);
    });

    it(`${kind}: EEPROM.write, Wire and SPI: bus events, EEPROM contents and the serial report`, () => {
      const circuit = boardCircuit(kind, hexOf("peripherals_ok"));
      const classic = new SimEngine();
      classic.load(circuit);
      const core = new CoreEngine();
      core.load(circuit);
      leadIn(classic, core);
      runTo([classic, core], 1, 400);
      const key = (e: object) => JSON.stringify(Object.fromEntries(Object.entries(e).filter(([k]) => k !== "t").sort(([a], [b]) => a.localeCompare(b))));
      const busClassic = classic.drainMcuBusEvents()["U1"] ?? [];
      const busCore = core.drainMcuBusEvents()["U1"] ?? [];
      expect(busCore.some((e) => e.bus === "i2c")).toBe(true);
      expect(busCore.some((e) => e.bus === "spi")).toBe(true);
      expect(busCore.map(key)).toEqual(busClassic.map(key));
      for (let k = 0; k < busCore.length; k++) expect(Math.abs(busCore[k]!.t - busClassic[k]!.t)).toBeLessThan(1e-12);
      expect(core.drainSerialOutput()["U1"]).toBe(classic.drainSerialOutput()["U1"]);
      const eeCore = core.readMcuEeprom("U1")!;
      const eeClassic = classic.readMcuEeprom("U1")!;
      expect(eeCore.length).toBe(1024);
      expect(Array.from(eeCore.subarray(0, 3))).toEqual([42, 43, 0xff]);
      expect(Array.from(eeCore)).toEqual(Array.from(eeClassic));
      expect(core.readMcuEeprom("G")).toBeNull();
    });

    it(`${kind}: undrained serial output and bus events survive a reload, as classic's board keeps them`, () => {
      const before = boardCircuit(kind, hexOf("serial_counter"));
      const after = boardCircuit(kind, hexOf("serial_counter"), [
        { id: "RX", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 4700 } } as Part,
      ]);
      const classic = new SimEngine();
      classic.load(before);
      const core = new CoreEngine();
      core.load(before);
      leadIn(classic, core);
      runTo([classic, core], 1, 500);
      // Drained once before the reload, so the marks travel with the board too.
      const firstClassic = classic.drainSerialOutput()["U1"] ?? "";
      const firstCore = core.drainSerialOutput()["U1"] ?? "";
      runTo([classic, core], 501, 777);
      classic.load(after);
      core.load(after);
      runTo([classic, core], 778, 1200);
      const restClassic = classic.drainSerialOutput()["U1"] ?? "";
      const restCore = core.drainSerialOutput()["U1"] ?? "";
      const all = (a: string, b: string) => a + b;
      const c = all(firstClassic, restClassic);
      const k = all(firstCore, restCore);
      expect(k.length).toBeGreaterThan(80);
      expect(Math.abs(c.length - k.length)).toBeLessThanOrEqual(1);
      expect(k.slice(0, Math.min(c.length, k.length))).toBe(c.slice(0, Math.min(c.length, k.length)));
      const tx = (es: Array<{ bus: string; cycle: number }>) => es.filter((e) => e.bus === "uart").map((e) => e.cycle);
      const bc = tx(classic.drainMcuBusEvents()["U1"] ?? []);
      const bk = tx(core.drainMcuBusEvents()["U1"] ?? []);
      expect(bk.length).toBeGreaterThan(80);
      expect(bk.slice(0, Math.min(bc.length, bk.length))).toEqual(bc.slice(0, Math.min(bc.length, bk.length)));
    });
  }
});
