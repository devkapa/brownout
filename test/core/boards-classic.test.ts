/**
 * W4-AVR P2: the Arduino Uno and Nano on the core against classic (core/README.md "MCU boards", compile/boards.ts).
 *
 * Classic stamps each step with the MCU drive state the PREVIOUS step left (it runs the MCU after the solve), so every
 * board edge shows one classic step late; the core shows an edge at its cycle time. The comparisons below therefore
 * align the core's step `i` with classic's step `i + 1`, and expect every timer-driven edge one classic step later.
 * An edge that answers an input (pin_echo) is different: classic's MCU sees the input only at the step-end solve and
 * then runs the whole next step, while the core reads it at the read's own cycle; when the sketch's loop latency
 * (up to ~55 us here) carries the core's edge past a step boundary, both show it in the same step. Frames where a
 * source-driven input or such an edge sits at different levels in the aligned pair are skipped (and counted).
 * Voltages are held to W0 (100 uV + 1e-3 |v|), currents to 1 nA + 1e-3 |i|.
 */

import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { AVR_START_UP_S, setAvr8Module } from "../../src/sim/engine/arduino.js";
import { retimedAvr8 } from "./avr-manual-time.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CoreUnsupportedError } from "../../src/core/errors.js";
import { CORE_KIND_CODES, CORE_RECORD_SHAPES } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

const FIXTURES = join(__dirname, "../sim/engine/__fixtures__");
const hexOf = (name: string): string => readFileSync(join(FIXTURES, `${name}.hex`), "utf8");
const H = 1e-4;

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;
const resistor = (id: string, ohms: number): Part => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: ohms } }) as Part;
const clock = (id: string, frequency: number, delay: number): Part =>
  ({ id, kind: "clock", pins: [{ id: "out" }, { id: "gnd" }], params: { frequency, duty: 0.5, v_high: 5, v_low: 0, delay } }) as Part;

/** A board `U1` grounded at `G`, plus `parts` and `wires`. */
function boardCircuit(kind: Board, hex: string, parts: Part[], wires: Wire[], usbPower = 1): SimCircuit {
  return {
    components: [
      { id: "U1", kind, pins: boardPins(kind).map((id) => ({ id })), params: { vcc: 5, hex, usb_power: usbPower } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      ...parts,
    ],
    wires: [wire("U1", "gnd", "G", "gnd"), ...wires],
  } as SimCircuit;
}

interface Frame {
  netV: Record<string, number>;
  elementI: Record<string, number>;
}

interface Run {
  classic: Frame[];
  core: Frame[];
  core0: CoreEngine;
  /**
   * EDGEIC5d (R172 lag, classic's overrun): the board-pin edges classic's MCU made past its step's boundary cycle
   * (its last instruction ran over), by the core frame index k of the aligned pair they split (core k, classic
   * k + 1: classic shows the edge, the core shows it one frame later), with both engines' cycle at that step.
   */
  overrun?: { k: number; pin: string; cycle: number; end: number; classic: number; core: number }[];
}

/** The aligned pairs (by core frame index, in [a, b)) an edge of `pin` (any pin: undefined) in classic's overrun splits. */
function overrunSplit(run: Run, pin: string | undefined, a = 0, b = Infinity): Set<number> {
  const split = new Set<number>();
  for (const o of run.overrun ?? []) {
    if ((pin !== undefined && o.pin !== pin) || o.k < a || o.k >= b) continue;
    expect(o.core, `${o.pin} overrun edge at cycle ${o.cycle} > boundary ${o.end}: the boards' cycles`).toBe(o.classic);
    split.add(o.k);
  }
  return split;
}

// The parts of classic's ArduinoMcu the overrun record reads.
type ClassicBoard = { getStepPinEvents(): readonly { pin: string; cycle: number }[]; cpu: { cycles: number }; _cyclesOwed: number };

function runBoth(circuit: SimCircuit, steps: number): Run {
  const classic = new SimEngine();
  classic.load(circuit);
  const core = new CoreEngine();
  core.load(circuit);
  const out: Run = { classic: [], core: [], core0: core, overrun: [] };
  // EDGEIC5: both engines run a board's first cycle AVR_START_UP_S after the load. The steps and the edits are the
  // sketch's own time, after an unrecorded lead of the whole steps before the board's first cycle (floor: the step the
  // start-up ends in is recorded, so a sketch's first edge, a few cycles in, is too).
  const lead = Math.floor(AVR_START_UP_S / H);
  for (let i = 1; i <= lead; i++) {
    classic.step(H);
    core.advance(i * H);
  }
  const mcu = (classic as unknown as { state: { arduinos: Map<string, ClassicBoard> } }).state.arduinos.get("U1");
  for (let i = 1; i <= steps; i++) {
    classic.step(H);
    core.advance((lead + i) * H);
    // The step's boundary cycle: what classic still owes is (end - cycles) + a fraction, so its floor is end - cycles.
    const end = mcu ? mcu.cpu.cycles + Math.floor(mcu._cyclesOwed) : 0;
    for (const ev of mcu?.getStepPinEvents() ?? []) {
      if (ev.cycle > end) out.overrun!.push({ k: i - 1, pin: ev.pin, cycle: ev.cycle, end, classic: mcu!.cpu.cycles, core: core.mcuDebugSnapshot("U1")!.cycles });
    }
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() } });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() } });
  }
  return out;
}

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

/**
 * The worst W0 ratio over every net and element current, core step `i` against classic step `i + 1`. With
 * `skipLevelMismatch`, a frame where some net differs by more than 1 V (a logic level not yet aligned) is skipped.
 */
function worstAligned(run: Run, skipLevelMismatch = false): { v: number; i: number; where: string; skipped: number } {
  let v = 0;
  let i = 0;
  let where = "";
  let skipped = 0;
  for (let k = 0; k + 1 < run.core.length; k++) {
    const c = run.classic[k + 1]!;
    const o = run.core[k]!;
    if (skipLevelMismatch && Object.entries(c.netV).some(([net, want]) => Math.abs(o.netV[net]! - want) > 1)) {
      skipped++;
      continue;
    }
    for (const [net, want] of Object.entries(c.netV)) {
      const r = w0V(o.netV[net]!, want);
      if (r > v) [v, where] = [r, `step ${k} net ${net}: core ${o.netV[net]} classic ${want}`];
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      const r = w0I(o.elementI[id]!, want);
      if (r > i) i = r;
      if (r > 1) where += ` | step ${k} I(${id}): core ${o.elementI[id]} classic ${want}`;
    }
  }
  return { v, i, where, skipped };
}

/** The step indices at which `net` crosses 2.5 V. */
function edges(frames: Frame[], net: string): number[] {
  const out: number[] = [];
  let level = false;
  frames.forEach((f, k) => {
    const high = f.netV[net]! > 2.5;
    if (high !== level) out.push(k);
    level = high;
  });
  return out;
}

beforeAll(async () => {
  // AVRCYC3 (ruling 54): classic's boards run avr8js on the manual's cycle counts (avr-manual-time.ts: CBI 2,
  // interrupt entry 4, the SEI/RETI hold), the core's timing, so the lags below are classic's step lag alone.
  setAvr8Module(retimedAvr8);
  await initCore();
});

describe("MCU boards on the core vs classic", () => {
  it("the Nano's USB supply (host R, VUSB, Schottky) holds classic's 5v under the idle load", () => {
    for (const ambient of [25, 60]) {
      const c = boardCircuit("arduino_nano", hexOf("blink"), [], []);
      if (ambient !== 25) (c as { environment?: { temperatureC: number } }).environment = { temperatureC: ambient };
      const run = runBoth(c, 400);
      const v5 = run.core0.getNetIdForPin("U1", "5v")!;
      for (let k = 0; k + 1 < run.core.length; k++) {
        expect(w0V(run.core[k]!.netV[v5]!, run.classic[k + 1]!.netV[v5]!)).toBeLessThan(1);
      }
      // About 4.76 V: 5 V less 20 mA through 0.27 ohm and D1's ~0.23 V.
      expect(run.core.at(-1)!.netV[v5]).toBeGreaterThan(4.7);
      expect(run.core.at(-1)!.netV[v5]).toBeLessThan(4.8);
      const worst = worstAligned(run);
      expect(worst.v, worst.where).toBeLessThan(1);
      expect(worst.i, worst.where).toBeLessThan(1);
    }
  });

  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: blink on D13 into 220 ohm, edges one classic step later, voltages and currents within W0`, () => {
      const c = boardCircuit(kind, hexOf("blink"), [resistor("R1", 220)], [wire("U1", "d13", "R1", "a"), wire("R1", "b", "U1", "gnd")]);
      const run = runBoth(c, 25000);
      const d13 = run.core0.getNetIdForPin("U1", "d13")!;
      const core = edges(run.core, d13);
      const classic = edges(run.classic, d13);
      expect(core.length).toBeGreaterThan(150);
      expect(classic).toEqual(core.map((k) => k + 1));
      const worst = worstAligned(run);
      expect(worst.v, worst.where).toBeLessThan(1);
      expect(worst.i, worst.where).toBeLessThan(1);
    });

    for (const load of [false, true]) {
      it(`${kind}: pin_echo (D2/D3 clocked, D10 INPUT_PULLUP ${load ? "into 10k" : "floating"}) follows classic`, () => {
        const parts = [clock("CK2", 50, 0.00135), clock("CK3", 30, 0.00415), resistor("R13", 1000), ...(load ? [resistor("R10", 10000)] : [])];
        const wires = [
          wire("CK2", "out", "U1", "d2"),
          wire("CK2", "gnd", "U1", "gnd"),
          wire("CK3", "out", "U1", "d3"),
          wire("CK3", "gnd", "U1", "gnd"),
          wire("U1", "d13", "R13", "a"),
          wire("R13", "b", "U1", "gnd"),
          ...(load ? [wire("U1", "d10", "R10", "a"), wire("R10", "b", "U1", "gnd")] : []),
        ];
        const run = runBoth(boardCircuit(kind, hexOf("pin_echo"), parts, wires), 2000);
        let answered = 0;
        for (const pin of ["d13", "d12", "d11"]) {
          const net = run.core0.getNetIdForPin("U1", pin)!;
          const core = edges(run.core, net);
          const classic = edges(run.classic, net);
          expect(core.length, pin).toBeGreaterThan(pin === "d11" ? 30 : 5);
          expect(classic.length, pin).toBe(core.length);
          const lags = classic.map((k, e) => k - core[e]!);
          if (pin === "d11") {
            // millis()-timed, written from the same loop. On the manual's cycle counts every edge is exactly one
            // classic step later (R172). (Against avr8js's own timing the lags were 0, 1 or 2: edges 11, 12, 27 and
            // 28 at 0, 22, 32 and 33 at 2, the 2 cycles each timer0 entry adds moving the loop's phase; AVRCYC3.)
            lags.forEach((lag, e) => expect(lag, `${pin} edge ${e}: lags ${lags.join(" ")}`).toBe(1));
          } else {
            // Answers to D2/D3: one step later, or the same step when the loop latency crossed a step boundary.
            lags.forEach((lag, e) => expect([0, 1], `${pin} edge ${e}: lags ${lags.join(" ")}`).toContain(lag));
          }
          answered += core.length;
        }
        const worst = worstAligned(run, true);
        // Each answered or source edge leaves at most one unaligned frame.
        expect(worst.skipped).toBeLessThanOrEqual(2 * answered);
        expect(worst.v, worst.where).toBeLessThan(1);
        expect(worst.i, worst.where).toBeLessThan(1);
        // The pull-up: 35 kohm to the board's own 5v, floating reads the rail, loaded reads the divider.
        const last = run.core.at(-1)!.netV;
        const v5 = last[run.core0.getNetIdForPin("U1", "5v")!]!;
        const d10 = last[run.core0.getNetIdForPin("U1", "d10")!]!;
        expect(w0V(d10, load ? (v5 * 10000) / (10000 + 35000) : v5)).toBeLessThan(1);
      });
    }
  }

  it("readout: the board's elementI is its USB source's current alone, 0 with USB off", () => {
    // USB on: classic's x[k] of the :usb branch (negative: the source delivers), not the idle or path resistor's.
    const on = runBoth(boardCircuit("arduino_nano", hexOf("blink"), [], []), 50);
    const iOn = on.core.at(-1)!.elementI.U1!;
    expect(iOn).toBeLessThan(-0.019);
    expect(w0I(iOn, on.classic.at(-1)!.elementI.U1!)).toBeLessThan(1);
    // USB off, powered by a bench 5 V on the 5v pin: no USB record, so 0 as classic's.
    for (const kind of ["arduino_uno", "arduino_nano"] as const) {
      const c = boardCircuit(
        kind,
        hexOf("blink"),
        [{ id: "V1", kind: "voltage_source", pins: [{ id: "p" }, { id: "n" }], params: { voltage: 5 } } as Part],
        [wire("V1", "p", "U1", "5v"), wire("V1", "n", "U1", "gnd")],
        0,
      );
      const run = runBoth(c, 50);
      expect(run.core.at(-1)!.elementI.U1).toBe(0);
      expect(run.classic.at(-1)!.elementI.U1).toBe(0);
      // The idle load: 5 V / (5 V / idle current) through V1.
      expect(w0I(run.core.at(-1)!.elementI.V1!, run.classic.at(-1)!.elementI.V1!)).toBeLessThan(1);
    }
  });
});

/**
 * W4-AVR P3b: interrupts on board inputs and the ADC tap, against classic. The interrupt sketches have empty loops,
 * so the core sees D2/D8 only through its crossing watch (classic sets every input each step); each ISR edge shows
 * one classic step later, or in the same step when the ISR latency carries the core's edge past a step boundary.
 */
describe("MCU board interrupts and ADC on the core vs classic", () => {
  const capacitor = (id: string, farads: number): Part =>
    ({ id, kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: farads } }) as Part;

  function sameEdges(run: Run, pins: string[], atLeast: number): number {
    let total = 0;
    for (const pin of pins) {
      const net = run.core0.getNetIdForPin("U1", pin)!;
      const core = edges(run.core, net);
      const classic = edges(run.classic, net);
      expect(core.length, pin).toBeGreaterThanOrEqual(atLeast);
      expect(classic.length, pin).toBe(core.length);
      const lags = classic.map((k, e) => k - core[e]!);
      lags.forEach((lag, e) => expect([0, 1], `${pin} edge ${e}: lags ${lags.join(" ")}`).toContain(lag));
      total += core.length;
    }
    return total;
  }

  const modes = [
    { mode: "RISING", strap: [] as Wire[], d13: 5 },
    { mode: "FALLING", strap: [wire("U1", "d5", "RS", "a"), wire("RS", "b", "U1", "gnd")], d13: 5 },
    { mode: "CHANGE", strap: [wire("U1", "d4", "RS", "a"), wire("RS", "b", "U1", "gnd")], d13: 10 },
  ];
  for (const kind of ["arduino_uno", "arduino_nano"] as Board[]) {
    for (const { mode, strap, d13 } of modes) {
      it(`${kind}: attachInterrupt(D2, ${mode}) counts a 50 Hz clock's edges as classic does`, () => {
        // A strap is 1 kohm to gnd (LOW against the 35 kohm pull-up); it sits unwired for RISING.
        const parts = [clock("CK2", 50, 0.00135), resistor("R13", 1000), resistor("RS", 1000)];
        const wires = [wire("CK2", "out", "U1", "d2"), wire("CK2", "gnd", "U1", "gnd"), wire("U1", "d13", "R13", "a"), wire("R13", "b", "U1", "gnd"), ...strap];
        const run = runBoth(boardCircuit(kind, hexOf("int_edges"), parts, wires), 2000);
        const answered = sameEdges(run, ["d13", "d12"], 0);
        expect(edges(run.core, run.core0.getNetIdForPin("U1", "d13")!).length).toBeGreaterThanOrEqual(d13);
        const worst = worstAligned(run, true);
        expect(worst.skipped).toBeLessThanOrEqual(2 * answered + 40);
        expect(worst.v, worst.where).toBeLessThan(1);
        expect(worst.i, worst.where).toBeLessThan(1);
      });
    }

    it(`${kind}: a PCINT on D8 (port B) toggles D7 at each clock change as classic does`, () => {
      const parts = [clock("CK8", 40, 0.00215)];
      const wires = [wire("CK8", "out", "U1", "d8"), wire("CK8", "gnd", "U1", "gnd")];
      const run = runBoth(boardCircuit(kind, hexOf("pcint_b"), parts, wires), 2000);
      sameEdges(run, ["d7"], 12);
    });
  }

  /** The 10-bit sample adc_bits shows on D2-D11, per frame. */
  function samples(run: Run, frames: Frame[]): number[] {
    const nets = ["d2", "d3", "d4", "d5", "d6", "d7", "d8", "d9", "d10", "d11"].map((p) => run.core0.getNetIdForPin("U1", p)!);
    return frames.map((f) => nets.reduce((v, net, bit) => v | ((f.netV[net]! > 2.5 ? 1 : 0) << bit), 0));
  }

  /**
   * AVCC1 (release blocker 61): the core reads against the board's own AVCC, its 5 V rail above GND (a USB Uno's sits
   * near 4.98 V under its idle draw), classic against avr8js's constant 5.0 V. ATmega328/P (Atmel-42735B) section 28.7
   * p.315: ADC = floor(VIN * 1024 / VREF), clamped to 1023; REFS 01 (analogRead's DEFAULT) is AVCC, Table 28-3 p.316.
   * The formula is evaluated on the core's own frame volts (A0 and the rail, above GND); the rail must hold still to
   * 1 uV over the frames compared, so its frame value is the one at the sample-and-hold instant. A sample shown over
   * frames k - 1 and k was taken by the end of frame k - 1, and no earlier than 14 frames (1.4 ms, H = 0.1 ms) before
   * that: adc_bits's loop is one conversion (13 ADC clocks of 8 us, ~0.1 ms) plus delay(1), so the latest sample
   * shown is under 1.4 ms old. With A0 still or rising it lies between the formula on frame k - 15's A0 and on frame
   * k - 1's: exactly the formula for a still A0.
   * Which sample a frame holds, and when it changes, is still classic's: core frame `k` against classic frame `k + 1`,
   * where both held their sample over the frame before, each read back to volts against its own reference
   * (count * VREF / 1024) and agreeing within one LSB of classic's 5.0 V (the bound the classic-only test held).
   */
  function againstAvcc(run: Run): { compared: number; worstV: number; whereV: string; misses: string[] } {
    const core = samples(run, run.core);
    const classic = samples(run, run.classic);
    const net = (p: string) => run.core0.getNetIdForPin("U1", p)!;
    const [a0, v5, gnd] = [net("a0"), net("5v"), net("gnd")];
    const avcc = (k: number) => run.core[k]!.netV[v5]! - run.core[k]!.netV[gnd]!;
    let [compared, worstV, whereV] = [0, 0, ""];
    const misses: string[] = [];
    for (let k = 20; k + 1 < core.length; k++) {
      if (core[k] !== core[k - 1] || classic[k + 1] !== classic[k]) continue;
      compared++;
      expect(Math.abs(avcc(k) - avcc(k - 1)), `rail still over frame ${k}`).toBeLessThan(1e-6);
      const formula = (j: number) => Math.min(1023, Math.floor(((run.core[j]!.netV[a0]! - run.core[j]!.netV[gnd]!) * 1024) / avcc(j)));
      const [lo, hi] = [formula(k - 15), formula(k - 1)];
      if ((core[k]! < lo || core[k]! > hi) && misses.length < 5) misses.push(`frame ${k}: core ${core[k]} formula ${lo}..${hi}`);
      const d = Math.abs((core[k]! * avcc(k)) / 1024 - (classic[k + 1]! * 5) / 1024);
      if (d > worstV) [worstV, whereV] = [d, `step ${k}: core ${core[k]} on ${avcc(k)} V, classic ${classic[k + 1]} on 5 V`];
    }
    return { compared, worstV, whereV, misses };
  }

  for (const kind of ["arduino_uno", "arduino_nano"] as Board[]) {
    it(`${kind}: analogRead of a 10k/22k divider reads against the board's own AVCC, its samples classic's`, () => {
      const parts = [resistor("RA", 10000), resistor("RB", 22000)];
      const wires = [wire("U1", "5v", "RA", "a"), wire("RA", "b", "U1", "a0"), wire("U1", "a0", "RB", "a"), wire("RB", "b", "U1", "gnd")];
      const run = runBoth(boardCircuit(kind, hexOf("adc_bits"), parts, wires), 400);
      const { compared, worstV, whereV, misses } = againstAvcc(run);
      expect(compared).toBeGreaterThan(300);
      expect(misses, "the datasheet formula on the core's AVCC").toEqual([]);
      expect(worstV, whereV).toBeLessThanOrEqual(5 / 1024);
      // The divider's ratio, 22/32 of the rail whatever it is: floor(0.6875 * 1024) = 704 (one under at the boundary).
      expect([703, 704]).toContain(samples(run, run.core).at(-1));
    });

    it(`${kind}: analogRead of a divider of a rail sagging under a 47 ohm load reads ratiometrically (AVCC1)`, () => {
      // The rail (USB through the board's path, under its idle draw and 47 ohm) sits measurably below 5 V; A0 on a
      // 10k/15k divider of it reads floor(15/25 * 1024) = 614 whatever the rail (section 28.7 p.315, VREF = AVCC),
      // where a fixed 5.0 V reference reads A0's volts over 5.0 (610 at 4.97 V).
      const parts = [resistor("RL", 47), resistor("RA", 10000), resistor("RB", 15000)];
      const wires = [wire("U1", "5v", "RL", "a"), wire("RL", "b", "U1", "gnd"), wire("U1", "5v", "RA", "a"), wire("RA", "b", "U1", "a0"), wire("U1", "a0", "RB", "a"), wire("RB", "b", "U1", "gnd")];
      const run = runBoth(boardCircuit(kind, hexOf("adc_bits"), parts, wires), 400);
      const net = (p: string) => run.core0.getNetIdForPin("U1", p)!;
      const last = run.core.at(-1)!;
      const rail = last.netV[net("5v")]! - last.netV[net("gnd")]!;
      expect(rail, "the rail sags measurably under the load").toBeLessThan(4.97);
      const s = samples(run, run.core);
      expect(s.slice(100), `rail ${rail} V`).toEqual(s.slice(100).map(() => Math.floor((15 / 25) * 1024)));
      const { compared, worstV, whereV, misses } = againstAvcc(run);
      expect(compared).toBeGreaterThan(300);
      expect(misses).toEqual([]);
      expect(worstV, whereV).toBeLessThanOrEqual(5 / 1024);
    });

    it(`${kind}: analogRead of an RC charging node (100k into 10 uF) reads against the board's own AVCC, its samples classic's`, () => {
      const parts = [resistor("RC", 100000), capacitor("C1", 10e-6)];
      const wires = [wire("U1", "5v", "RC", "a"), wire("RC", "b", "U1", "a0"), wire("U1", "a0", "C1", "a"), wire("C1", "b", "U1", "gnd")];
      const run = runBoth(boardCircuit(kind, hexOf("adc_bits"), parts, wires), 2000);
      const { compared, worstV, whereV, misses } = againstAvcc(run);
      expect(compared).toBeGreaterThan(1000);
      expect(misses, "the datasheet formula on the core's AVCC, between the frames around the sample").toEqual([]);
      expect(worstV, whereV).toBeLessThanOrEqual(5 / 1024);
      const s = samples(run, run.core);
      expect(s.at(-1)! - s[50]!).toBeGreaterThan(100);
    });
  }
});

describe("MCU board carried across a reload (W4-AVR P3b item 2)", () => {
  // Classic keeps a running board through a reload and reboots it only on a new hex (SE:3416); usb_power is not
  // live, its toggle is such a reload (orchestrator ruling, option (a)).
  // `supplied` puts a 5 V source on the 5v pin, so the board runs with usb_power off too.
  function reloadRun(edit: (c: SimCircuit) => SimCircuit, at: number, steps: number, usbPower = 1, supplied = false, kind: Board = "arduino_uno"): Run {
    const parts = [resistor("R13", 1000)];
    const wires = [wire("U1", "d13", "R13", "a"), wire("R13", "b", "U1", "gnd")];
    if (supplied) {
      parts.push({ id: "VS", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } } as Part);
      wires.push(wire("VS", "pos", "U1", "5v"), wire("VS", "neg", "U1", "gnd"));
    }
    const before = boardCircuit(kind, hexOf("blink"), parts, wires, usbPower);
    const classic = new SimEngine();
    classic.load(before);
    const core = new CoreEngine();
    core.load(before);
    const out: Run = { classic: [], core: [], core0: core, overrun: [] };
    for (let i = 1; i <= steps; i++) {
      if (i === at) {
        const after = edit(before);
        classic.load(after);
        core.load(after);
      }
      classic.step(H);
      core.advance(i * H);
      out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() } });
      out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() } });
    }
    return out;
  }
  // Classic's edge lands a step after the core's (step-then-read), so an edge in the last steps is in one list only.
  const d13Edges = (run: Run, frames: Frame[]) => edges(frames, run.core0.getNetIdForPin("U1", "d13")!).filter((k) => k < frames.length - 2);
  // blink toggles D13 every 12.5 ms (125 steps); a reload at a whole number of periods would hide a reboot.
  const AT = 3060;

  it("an edit elsewhere keeps the board running: blink's toggles stay where classic's are", () => {
    const run = reloadRun((c) => ({ ...c, components: [...c.components, resistor("RX", 4700)] }), AT, 11000);
    const core = d13Edges(run, run.core);
    const classic = d13Edges(run, run.classic);
    expect(core.length).toBeGreaterThanOrEqual(2);
    expect(classic.length).toBe(core.length);
    classic.forEach((k, e) => expect([0, 1], `edge ${e}: ${classic.join(" ")} vs ${core.join(" ")}`).toContain(k - core[e]!));
  });

  it("a new hex reboots the board, as classic's does", () => {
    // blink from a cold start at the reload: its toggles move by the reload's place in its period, on both.
    const run = reloadRun((c) => ({ ...c, components: c.components.map((p) => (p.id === "U1" ? { ...p, params: { ...p.params, hex: `${p.params.hex}\n` } } : p)) }), AT, 11000);
    const core = d13Edges(run, run.core);
    // EDGEIC5: the rebooted board runs its first cycle AVR_START_UP_S after the reload on both engines (its pins inputs
    // until then; D13 is already low here), and blink's setup drives D13 high a few us in: one edge in the start-up's
    // window, the restart, on the core in the step the start-up ends in and on classic a step later.
    const restart = AT - 1 + Math.floor(AVR_START_UP_S / H);
    expect(core.filter((k) => k >= AT - 1 && k <= restart + 1)).toEqual([restart]);
    const classic = d13Edges(run, run.classic);
    expect(classic.filter((k) => k >= AT - 1 && k <= restart + 1)).toEqual([restart + 1]);
    expect(classic.length).toBe(core.length);
    classic.forEach((k, e) => expect([0, 1], `edge ${e}: ${classic.join(" ")} vs ${core.join(" ")}`).toContain(k - core[e]!));
    const keptRun = reloadRun((c) => ({ ...c, components: [...c.components, resistor("RX", 4700)] }), AT, 11000);
    expect(d13Edges(keptRun, keptRun.core)).not.toEqual(core);
  });

  // A usb_power toggle adds or drops the rail's records under the board's id; the board's own must still carry.
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    for (const [from, to] of [[1, 0], [0, 1]] as const) {
      it(`${kind}: a usb_power toggle ${from} -> ${to} keeps the board running, as classic's`, () => {
        const toggle = (c: SimCircuit): SimCircuit => ({ ...c, components: c.components.map((p) => (p.id === "U1" ? { ...p, params: { ...p.params, usb_power: to } } : p)) });
        const run = reloadRun(toggle, AT, 6000, from, true, kind);
        const core = d13Edges(run, run.core);
        const classic = d13Edges(run, run.classic);
        expect(core.filter((k) => k > AT).length).toBeGreaterThanOrEqual(2);
        expect(classic.length).toBe(core.length);
        classic.forEach((k, e) => expect([0, 1], `edge ${e}: ${classic.join(" ")} vs ${core.join(" ")}`).toContain(k - core[e]!));
        // And not a reboot that happens to land near classic's edges: the same edges as a run that never toggled.
        const still = reloadRun((c) => c, AT, 6000, from, true, kind);
        expect(core).toEqual(d13Edges(still, still.core));
      });
    }
  }

  it("usb_power is no live param on the core", () => {
    for (const kind of ["arduino_uno", "arduino_nano"] as const) expect(CORE_RECORD_SHAPES.get(CORE_KIND_CODES[kind])!.liveParams).toEqual([]);
  });
});

describe("MCU board PWM and tone() on the core vs classic (W4-AVR P3b PWM)", () => {
  const led = (id: string): Part => ({ id, kind: "led", pins: [{ id: "a" }, { id: "k" }], params: {} }) as Part;
  /** An LED + 220 ohm from each pin to gnd. */
  function leds(pins: string[]): { parts: Part[]; wires: Wire[] } {
    const parts: Part[] = [];
    const wires: Wire[] = [];
    for (const p of pins) {
      parts.push(resistor(`R_${p}`, 220), led(`L_${p}`));
      wires.push(wire("U1", p, `R_${p}`, "a"), wire(`R_${p}`, "b", `L_${p}`, "a"), wire(`L_${p}`, "k", "U1", "gnd"));
    }
    return { parts, wires };
  }

  /** Core edges against classic's: the same count, each classic edge 0 or 1 frame after the core's. */
  function alignedEdges(run: Run, pin: string): number[] {
    const net = run.core0.getNetIdForPin("U1", pin)!;
    const core = edges(run.core, net);
    const classic = edges(run.classic, net);
    expect(core.length, `${pin}: core ${core.slice(0, 12).join(" ")} classic ${classic.slice(0, 12).join(" ")}`).toBe(classic.length);
    const lags = classic.map((k, e) => k - core[e]!);
    lags.forEach((lag, e) => expect([0, 1], `${pin} edge ${e}: lags ${lags.join(" ")}`).toContain(lag));
    return core;
  }

  /**
   * Mean current of `id` over core frames [a, b) and classic frames [a + 1, b + 1), without the pairs an edge of `pin`
   * in classic's overrun splits (R172 lag, EDGEIC5d: the core shows that edge a frame later, at its own cycle). Each
   * such pair must have both boards standing at the same cycle, so the edge is the same cycle on both.
   */
  function meanI(run: Run, id: string, a: number, b: number, pin: string): { core: number; classic: number } {
    const split = overrunSplit(run, pin, a, b);
    let core = 0;
    let classic = 0;
    for (let k = a; k < b; k++) {
      if (split.has(k)) continue;
      core += run.core[k]!.elementI[id]!;
      classic += run.classic[k + 1]!.elementI[id]!;
    }
    const n = b - a - split.size;
    return { core: core / n, classic: classic / n };
  }

  // [pin, timer channel, expected period in frames of 100 us, duty]
  const pwm: [string, string, number, number][] = [
    ["d3", "OC2B phase-correct", 1 / (16e6 / 64 / 510) / H, 64 / 255],
    ["d5", "OC0B fast", 1 / (16e6 / 64 / 256) / H, 128 / 256],
    ["d9", "OC1A phase-correct", 1 / (16e6 / 64 / 510) / H, 192 / 255],
    ["d11", "OC2A phase-correct", 1 / (16e6 / 64 / 510) / H, 32 / 255],
  ];
  for (const kind of ["arduino_uno", "arduino_nano"] as Board[]) {
    it(`${kind}: analogWrite drives LEDs at the timers' cycle times, mean current within W0 of classic`, () => {
      const { parts, wires } = leds(["d3", "d5", "d6", "d9", "d10", "d11"]);
      const run = runBoth(boardCircuit(kind, hexOf("pwm_levels"), parts, wires), 1000);
      for (const [pin, what, period, duty] of pwm) {
        const core = alignedEdges(run, pin);
        // Whole periods: from the second rising edge to the last rising edge.
        const rising = core.filter((_, e) => e % 2 === 0);
        expect(rising.length, `${pin} ${what}`).toBeGreaterThan(10);
        const [a, b] = [rising[1]!, rising.at(-1)!];
        const periods = rising.length - 2;
        expect((b - a) / periods, `${pin} ${what} period`).toBeCloseTo(period, 0);
        const m = meanI(run, `R_${pin}`, a, b, pin);
        expect(w0I(m.core, m.classic), `${pin} ${what}: mean I core ${m.core} classic ${m.classic}`).toBeLessThan(1);
        // The LED's on-current at about 5 V through 220 ohm, scaled by the duty (sampling at 100 us aliases).
        expect(m.core / duty, `${pin} ${what}`).toBeGreaterThan(0.008);
        expect(m.core / duty, `${pin} ${what}`).toBeLessThan(0.02);
      }
      // analogWrite(0) and (255) are digitalWrite LOW/HIGH: a steady level from the first frame on.
      const d6 = run.core0.getNetIdForPin("U1", "d6")!;
      const d10 = run.core0.getNetIdForPin("U1", "d10")!;
      // d10 sits below 5 V by the pin's drive resistance under the LED's current; classic's does the same (but for the
      // pairs another pin's edge in classic's overrun splits: the board's supply current differs there, R172 lag).
      const split = overrunSplit(run, undefined);
      for (let k = 5; k + 1 < run.core.length; k++) {
        expect(run.core[k]!.netV[d6]!, `d6 frame ${k}`).toBeLessThan(0.1);
        expect(run.core[k]!.netV[d10]!, `d10 frame ${k}`).toBeGreaterThan(3.5);
        if (!split.has(k)) expect(w0V(run.core[k]!.netV[d10]!, run.classic[k + 1]!.netV[d10]!), `d10 frame ${k}`).toBeLessThan(1);
      }
      expect(edges(run.core, d6).length).toBe(edges(run.classic, d6).length);
      expect(edges(run.core, d10).length).toBe(edges(run.classic, d10).length);
      const worst = worstAligned(run, true);
      expect(worst.v, worst.where).toBeLessThan(1);
      expect(worst.i, worst.where).toBeLessThan(1);
    });

    it(`${kind}: tone(8, 1000) toggles d8 at 1 kHz, edges where classic's are`, () => {
      const { parts, wires } = leds(["d8"]);
      const run = runBoth(boardCircuit(kind, hexOf("tone_pin"), parts, wires), 600);
      const core = alignedEdges(run, "d8");
      const rising = core.filter((_, e) => e % 2 === 0);
      expect(rising.length).toBeGreaterThan(40);
      expect((rising.at(-1)! - rising[1]!) / (rising.length - 2)).toBeCloseTo(10, 1);
      const m = meanI(run, "R_d8", rising[1]!, rising.at(-1)!, "d8");
      expect(w0I(m.core, m.classic), `mean I core ${m.core} classic ${m.classic}`).toBeLessThan(1);
    });
  }
});

/**
 * W4AVR-22: a driver whose pin sits on the datum (wired straight to gnd). Classic stamps an INPUT_PULLUP pin's
 * 35 kohm to the board's 5v whatever the pin's node (sim-engine.ts stampResistor), so a strapped pin draws
 * V(5v)/35k from the supply; it drops a logic output on the reference net (`_stampDigitalOutput`'s `node < 0`
 * return), so a HIGH output shorted to gnd draws nothing there. The core must match both.
 */
describe("IC driver pin on gnd vs classic (W4AVR-22)", () => {
  const bench = (kind: Board, wires: Wire[]): SimCircuit =>
    boardCircuit(
      kind,
      hexOf("int_edges"),
      [{ id: "V1", kind: "voltage_source", pins: [{ id: "p" }, { id: "n" }], params: { voltage: 5 } } as Part],
      [wire("V1", "p", "U1", "5v"), wire("V1", "n", "U1", "gnd"), ...wires],
      0,
    );
  const strap = [wire("U1", "d4", "U1", "gnd"), wire("U1", "d5", "U1", "gnd")];

  for (const kind of ["arduino_uno", "arduino_nano"] as Board[]) {
    for (const supply of ["bench", "usb"] as const) {
      it(`${kind} on ${supply}: two INPUT_PULLUP pins strapped to gnd draw V(5v)/35k each, as classic`, () => {
        const make = (w: Wire[]) => (supply === "bench" ? bench(kind, w) : boardCircuit(kind, hexOf("int_edges"), [], w));
        const meter = supply === "bench" ? "V1" : "U1";
        const free = runBoth(make([]), 200);
        const run = runBoth(make(strap), 200);
        const v5 = run.core0.getNetIdForPin("U1", "5v")!;
        const c = run.classic.at(-1)!;
        const o = run.core.at(-1)!;
        expect(w0I(o.elementI[meter]!, c.elementI[meter]!), `I(${meter}) core ${o.elementI[meter]} classic ${c.elementI[meter]}`).toBeLessThan(1);
        expect(w0V(o.netV[v5]!, c.netV[v5]!), `5v core ${o.netV[v5]} classic ${c.netV[v5]}`).toBeLessThan(1);
        // The strap's own draw, so a supply both engines ignore cannot pass this: classic's 2 * V(5v)/35k.
        const drawCore = Math.abs(o.elementI[meter]! - free.core.at(-1)!.elementI[meter]!);
        const drawClassic = Math.abs(c.elementI[meter]! - free.classic.at(-1)!.elementI[meter]!);
        expect(drawClassic).toBeGreaterThan(2.6e-4);
        expect(w0I(drawCore, drawClassic), `strap draw core ${drawCore} classic ${drawClassic}`).toBeLessThan(1);
        expect(worstAligned(run, true).v).toBeLessThan(1);
      });
    }
  }

  it("a 74LS04 output driven HIGH and shorted to gnd: supply current and output node as classic (which drops it)", () => {
    const pins = ["vcc", "gnd", "1a", "1y", "2a", "2y", "3a", "3y", "4a", "4y", "5a", "5y", "6a", "6y"];
    const circuit = {
      components: [
        { id: "V1", kind: "voltage_source", pins: [{ id: "p" }, { id: "n" }], params: { voltage: 5 } },
        { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} },
        { id: "U2", kind: "74ls04", pins: pins.map((id) => ({ id })), params: {} },
      ],
      wires: [
        wire("V1", "n", "G", "gnd"),
        wire("V1", "p", "U2", "vcc"),
        wire("U2", "gnd", "G", "gnd"),
        wire("U2", "1a", "G", "gnd"),
        wire("U2", "1y", "G", "gnd"),
      ],
    } as SimCircuit;
    const run = runBoth(circuit, 50);
    const c = run.classic.at(-1)!;
    const o = run.core.at(-1)!;
    const y = run.core0.getNetIdForPin("U2", "1y")!;
    expect(w0I(o.elementI.V1!, c.elementI.V1!), `I(V1) core ${o.elementI.V1} classic ${c.elementI.V1}`).toBeLessThan(1);
    expect(w0V(o.netV[y] ?? 0, c.netV[y] ?? 0), `1y core ${o.netV[y]} classic ${c.netV[y]}`).toBeLessThan(1);
  });
});

/**
 * W4AVR-25 (W4-AVR P4): the Uno's USB polyfuse F1 and the boards' supply_overvoltage, against classic. Classic trips
 * F1 on the shared PTC model (ptc.ts: I^2t past 3 Ihold^2 0.1, 200x rNormal tripped, recovery after 2 s of low
 * current and low tripped dissipation) on |I| of the USB branch; the Nano has no polyfuse. supply_overvoltage latches
 * when an accepted step puts v(5v) - v(gnd) past the ATmega328P's 6.0 V and changes no stamp; classic stamps no
 * `vin` or `3v3`, so neither is rated.
 */
describe("Uno polyfuse and supply overvoltage vs classic (W4AVR-25)", () => {
  interface Seq {
    classic: Frame[];
    core: Frame[];
    tripClassic: boolean[];
    tripCore: boolean[];
    core0: CoreEngine;
    classic0: SimEngine;
  }

  function startBoth(circuit: SimCircuit): Seq {
    const classic0 = new SimEngine();
    classic0.load(circuit);
    const core0 = new CoreEngine();
    core0.load(circuit);
    return { classic: [], core: [], tripClassic: [], tripCore: [], core0, classic0 };
  }

  function stepBoth(s: Seq, steps: number, h: number): void {
    const t0 = s.core0.simTime;
    for (let i = 1; i <= steps; i++) {
      s.classic0.step(h);
      s.core0.advance(t0 + i * h);
      s.classic.push({ netV: { ...s.classic0.getNetV() }, elementI: { ...s.classic0.getElementI() } });
      s.core.push({ netV: { ...s.core0.getNetV() }, elementI: { ...s.core0.getElementI() } });
      s.tripClassic.push(s.classic0.getPtcTripped().has("U1"));
      s.tripCore.push(s.core0.getPtcTripped().has("U1"));
    }
  }

  /** The steps at which `xs` changes, a first `true` counting as a change at 0. */
  const flips = (xs: boolean[]): number[] => xs.flatMap((x, k) => (k > 0 ? x !== xs[k - 1] : x) ? [k] : []);
  /** The steps after the first at which `xs` changes. */
  const changes = (xs: boolean[]): number[] => xs.flatMap((x, k) => (k > 0 && x !== xs[k - 1] ? [k] : []));
  /**
   * W4AVR-27: classic's supply_overvoltage `since` less the core's, which must lie in [-H, sinceSlack]. The core
   * latches at the crossing itself (a stepped partition holding the board's supply cuts its step there); classic at
   * the end of the H step that crossed, on its backward-Euler trajectory, which on an RC charge runs about
   * t H / (2 tau) behind the exact one (past W0 on a fast charge). So one step, plus the engines' own 5v gap at
   * classic's latch step, plus W0, read as time at classic's slope there. `v5` are each engine's 5v per H step.
   */
  const sinceSlack = (classicV5: number[], coreV5: number[], since: number): { slack: number; gap: number } => {
    const k = Math.round(since / H) - 1;
    const slope = (classicV5[k]! - classicV5[k - 1]!) / H;
    const gap = Math.abs(classicV5[k]! - coreV5[k]!);
    return { slack: H * 1.0001 + (gap + 1e-4 + 6e-3) / slope, gap };
  };
  const expectSinceNear = (core: number, classic: number, classicV5: number[], coreV5: number[], what: string): void => {
    const { slack, gap } = sinceSlack(classicV5, coreV5, classic);
    const msg = `${what} since core ${core} classic ${classic}, slack ${slack} (5v gap ${gap})`;
    expect(gap, msg).toBeLessThan(0.05);
    expect(classic - core, msg).toBeGreaterThanOrEqual(-H * 1.0001);
    expect(classic - core, msg).toBeLessThanOrEqual(slack);
  };
  const load = (ohms: number): { parts: Part[]; wires: Wire[] } => ({
    parts: [resistor("RL", ohms)],
    wires: [wire("U1", "5v", "RL", "a"), wire("RL", "b", "U1", "gnd")],
  });
  const withIdle = (c: SimCircuit, idleCurrent: number): SimCircuit => ({
    ...c,
    components: c.components.map((p) => (p.id === "U1" ? ({ ...p, params: { ...p.params, idleCurrent } } as Part) : p)),
  });

  for (const idle of [undefined, 0.002]) {
    it(`Uno on USB, 2 ohm on 5v (idle ${idle ?? "default"}): F1 trips at classic's step, the load comes off, it ${idle ? "recovers 2 s later" : "stays tripped (the idle load keeps it hot)"}`, () => {
      const { parts, wires } = load(2);
      let c = boardCircuit("arduino_uno", hexOf("blink"), parts, wires);
      if (idle !== undefined) c = withIdle(c, idle);
      const s = startBoth(c);
      stepBoth(s, 600, H);
      const tc = flips(s.tripClassic);
      const to = flips(s.tripCore);
      expect(tc.length, `classic trips ${tc}`).toBe(1);
      expect(to.length, `core trips ${to} classic ${tc}`).toBe(1);
      expect(Math.abs(to[0]! - tc[0]!), `trip step core ${to} classic ${tc}`).toBeLessThanOrEqual(1);
      const worst = worstAligned({ classic: s.classic, core: s.core, core0: s.core0 }, true);
      expect(worst.skipped).toBeLessThanOrEqual(2);
      expect(worst.v, worst.where).toBeLessThan(1);
      expect(worst.i, worst.where).toBeLessThan(1);
      // The load comes off (a reload: F1's state carries by the board's id in both).
      let off = boardCircuit("arduino_uno", hexOf("blink"), [], []);
      if (idle !== undefined) off = withIdle(off, idle);
      s.classic0.load(off);
      s.core0.load(off);
      const H2 = 1e-3;
      const at = s.classic.length;
      stepBoth(s, 2500, H2);
      const rc = changes(s.tripClassic.slice(at - 1)).map((k) => k - 1);
      const ro = changes(s.tripCore.slice(at - 1)).map((k) => k - 1);
      if (idle === undefined) {
        expect(rc, "classic stays tripped").toEqual([]);
        expect(ro, "core stays tripped").toEqual([]);
        expect(s.tripCore.at(-1)).toBe(true);
      } else {
        expect(rc.length, `classic recoveries ${rc}`).toBe(1);
        expect(ro.length, `core recoveries ${ro} classic ${rc}`).toBe(1);
        expect(Math.abs(ro[0]! - rc[0]!), `recovery step core ${ro} classic ${rc}`).toBeLessThanOrEqual(1);
      }
      const after = worstAligned({ classic: s.classic.slice(at), core: s.core.slice(at), core0: s.core0 }, true);
      expect(after.skipped).toBeLessThanOrEqual(2);
      expect(after.v, after.where).toBeLessThan(1);
      expect(after.i, after.where).toBeLessThan(1);
    });
  }

  // W4AVR-27: USB unplugged and replugged. Classic keeps F1's state by the board's id and cools it at I = 0 while
  // USB is off; replugged within 2 s it is still tripped (and the default idle load keeps it hot), after 2 s it has
  // recovered while unplugged.
  for (const offMs of [1000, 2500]) {
    it(`Uno: F1 tripped, USB unplugged for ${offMs} ms, replugged: F1 as classic (W4AVR-27)`, () => {
      const { parts, wires } = load(2);
      const s = startBoth(boardCircuit("arduino_uno", hexOf("blink"), parts, wires));
      stepBoth(s, 600, H);
      expect(s.tripClassic.at(-1)).toBe(true);
      expect(s.tripCore.at(-1)).toBe(true);
      const H2 = 1e-3;
      const unplugged = boardCircuit("arduino_uno", hexOf("blink"), [], [], 0);
      s.classic0.load(unplugged);
      s.core0.load(unplugged);
      const at = s.classic.length;
      stepBoth(s, offMs, H2);
      const rc = changes(s.tripClassic.slice(at - 1)).map((k) => k - 1);
      const ro = changes(s.tripCore.slice(at - 1)).map((k) => k - 1);
      expect(rc.length, `classic recoveries while unplugged ${rc}`).toBe(offMs > 2000 ? 1 : 0);
      expect(ro.length, `core recoveries while unplugged ${ro} classic ${rc}`).toBe(rc.length);
      if (rc.length) expect(Math.abs(ro[0]! - rc[0]!), `recovery step core ${ro} classic ${rc}`).toBeLessThanOrEqual(1);
      const replugged = boardCircuit("arduino_uno", hexOf("blink"), [], []);
      s.classic0.load(replugged);
      s.core0.load(replugged);
      const at2 = s.classic.length;
      stepBoth(s, 500, H2);
      expect(s.tripCore.slice(at2), "F1 after the replug, core vs classic").toEqual(s.tripClassic.slice(at2));
      expect(s.tripClassic.at(-1)).toBe(offMs < 2000);
      const after = worstAligned({ classic: s.classic.slice(at), core: s.core.slice(at), core0: s.core0 }, true);
      expect(after.skipped).toBeLessThanOrEqual(2);
      expect(after.v, after.where).toBeLessThan(1);
      expect(after.i, after.where).toBeLessThan(1);
    });
  }

  it("Nano on USB, 2 ohm on 5v: no polyfuse, so nothing trips; V and I as classic", () => {
    const { parts, wires } = load(2);
    const s = startBoth(boardCircuit("arduino_nano", hexOf("blink"), parts, wires));
    stepBoth(s, 600, H);
    expect(s.tripClassic.some(Boolean)).toBe(false);
    expect(s.tripCore.some(Boolean)).toBe(false);
    const worst = worstAligned({ classic: s.classic, core: s.core, core0: s.core0 }, true);
    expect(worst.skipped).toBe(0);
    expect(worst.v, worst.where).toBeLessThan(1);
    expect(worst.i, worst.where).toBeLessThan(1);
  });

  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind} USB off: a supply that steps 5 -> 7 V at 5 ms, and one that charges 1000 uF past 6 V, latch at classic's step`, () => {
      const stepped = boardCircuit(
        kind,
        hexOf("blink"),
        [{ id: "CK", kind: "clock", pins: [{ id: "out" }, { id: "gnd" }], params: { frequency: 10, duty: 0.5, v_high: 7, v_low: 5, delay: 0.005 } } as Part],
        [wire("CK", "out", "U1", "5v"), wire("CK", "gnd", "U1", "gnd")],
        0,
      );
      const charged = boardCircuit(
        kind,
        hexOf("blink"),
        [
          { id: "V1", kind: "voltage_source", pins: [{ id: "p" }, { id: "n" }], params: { voltage: 9 } } as Part,
          resistor("RS", 10),
          { id: "C1", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 1e-3 } } as Part,
        ],
        [wire("V1", "p", "RS", "a"), wire("RS", "b", "U1", "5v"), wire("V1", "n", "U1", "gnd"), wire("C1", "a", "U1", "5v"), wire("C1", "b", "U1", "gnd")],
        0,
      );
      for (const c of [stepped, charged]) {
        const s = startBoth(c);
        stepBoth(s, 400, H);
        const fc = Object.values(s.classic0.getFailures());
        const fo = Object.values(s.core0.getFailures());
        expect(fc.length).toBe(1);
        expect(fo.length, JSON.stringify(fo)).toBe(1);
        const k = Math.round(fc[0]!.since / H) - 1;
        const net = Object.keys(s.classic[k]!.netV).find((n) => s.classic[k]!.netV[n] === fc[0]!.value)!;
        expectSinceNear(fo[0]!.since, fc[0]!.since, s.classic.map((f) => f.netV[net]!), s.core.map((f) => f.netV[net]!), "");
        expect(fo[0]!.value, `value core ${fo[0]!.value} classic ${fc[0]!.value}`).toBeGreaterThan(6);
        expect(Math.abs(fo[0]!.value! - fc[0]!.value!), `value core ${fo[0]!.value} classic ${fc[0]!.value}`).toBeLessThan(0.05);
      }
    });
  }

  // W4AVR-27: a slow ramp through 6 V with nothing else switching: classic latches at the step 5v crosses 6.0 V; the
  // core must not wait for the board's next service (blink's next timer, up to ~1 ms on). The core runs in 10 ms
  // host chunks, as the app's frames do, so no host stop lands near the crossing. An RC (9 V behind 1 kohm into
  // 100 uF, a 1 mA idle board: a Stepped partition holding the board's supply) and a bench PSU in CC (0.5 A into
  // 10 mF, the PSU's rail) cross 6 V at about 0.13 s. "Within a step" as `expectSinceNear` reads it.
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind} USB off: a slow ramp through 6 V latches within a step of classic, the core in 10 ms chunks (W4AVR-27)`, () => {
      const cap: Part = { id: "C1", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 1e-2 } } as Part;
      const capWires = [wire("C1", "a", "U1", "5v"), wire("C1", "b", "U1", "gnd")];
      const rc = withIdle(
        boardCircuit(
          kind,
          hexOf("blink"),
          [{ id: "V1", kind: "voltage_source", pins: [{ id: "p" }, { id: "n" }], params: { voltage: 9 } } as Part, resistor("RS", 1000), { ...cap, params: { capacitance: 1e-4 } } as Part],
          [wire("V1", "p", "RS", "a"), wire("RS", "b", "U1", "5v"), wire("V1", "n", "U1", "gnd"), ...capWires],
          0,
        ),
        0.001,
      );
      const cc = boardCircuit(
        kind,
        hexOf("blink"),
        [{ id: "P1", kind: "bench_psu", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 9, iLimit: 0.5 } } as Part, cap],
        [wire("P1", "pos", "U1", "5v"), wire("P1", "neg", "U1", "gnd"), ...capWires],
        0,
      );
      for (const [name, c] of [["rc", rc], ["cc", cc]] as const) {
        // Classic and a core stepped per H give each engine's 5v trajectory; a second core in 10 ms chunks latches.
        const s = startBoth(c);
        stepBoth(s, 2000, H);
        const core = new CoreEngine();
        core.load(c);
        for (let k = 1; k <= 20; k++) core.advance(k * 0.01);
        const fc = Object.values(s.classic0.getFailures());
        const fo = Object.values(core.getFailures());
        expect(fc.map((f) => f.kind), `${name} classic`).toEqual(["supply_overvoltage"]);
        expect(fc[0]!.since, `${name} classic crosses mid-run`).toBeGreaterThan(0.05);
        expect(fo.map((f) => f.kind), `${name} ${JSON.stringify(fo)}`).toEqual(["supply_overvoltage"]);
        const k = Math.round(fc[0]!.since / H) - 1;
        const net = Object.keys(s.classic[k]!.netV).find((n) => s.classic[k]!.netV[n] === fc[0]!.value)!;
        expectSinceNear(fo[0]!.since, fc[0]!.since, s.classic.map((f) => f.netV[net]!), s.core.map((f) => f.netV[net]!), name);
        expect(w0V(fo[0]!.value!, fc[0]!.value!), `${name} value core ${fo[0]!.value} classic ${fc[0]!.value}`).toBeLessThan(1);
      }
    });
  }

  const psu = (id: string, voltage: number): Part => ({ id, kind: "bench_psu", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage, iLimit: 3 } }) as Part;
  const cases: { pin: string; volts: number }[] = [
    { pin: "5v", volts: 5.5 },
    { pin: "5v", volts: 6 },
    { pin: "5v", volts: 9 },
    { pin: "vin", volts: 12 },
    { pin: "vin", volts: 20 },
    { pin: "3v3", volts: 5 },
  ];
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    for (const usb of [1, 0]) {
      for (const { pin, volts } of cases) {
        it(`${kind} USB ${usb ? "on" : "off"}: a bench ${volts} V into ${pin}: failures, F1 and V/I as classic`, () => {
          const c = boardCircuit(kind, hexOf("blink"), [psu("P1", volts)], [wire("P1", "pos", "U1", pin), wire("P1", "neg", "U1", "gnd")], usb);
          const u1 = c.components[0]!;
          if (!u1.pins.some((p) => p.id === pin)) u1.pins.push({ id: pin });
          const s = startBoth(c);
          stepBoth(s, 300, H);
          const fc = s.classic0.getFailures();
          const fo = s.core0.getFailures();
          expect(Object.keys(fo), `core ${JSON.stringify(fo)} classic ${JSON.stringify(fc)}`).toEqual(Object.keys(fc));
          for (const [key, want] of Object.entries(fc)) {
            const got = fo[key]!;
            expect(got.kind).toBe(want.kind);
            expect(got.pinId).toBe(want.pinId);
            expect(got.limit).toBe(want.limit);
            expect(w0V(got.value!, want.value!), `${key} value core ${got.value} classic ${want.value}`).toBeLessThan(1);
            expect(Math.abs(got.since - want.since), `${key} since core ${got.since} classic ${want.since}`).toBeLessThanOrEqual(H * 1.0001);
            expect(got.message.replace(/reached [\d.]+ V/, ""), "message").toBe(want.message.replace(/reached [\d.]+ V/, ""));
          }
          expect(flips(s.tripCore), `F1 core vs classic ${flips(s.tripClassic)}`).toEqual(flips(s.tripClassic).map((k) => k));
          const worst = worstAligned({ classic: s.classic, core: s.core, core0: s.core0 }, true);
          expect(worst.skipped).toBeLessThanOrEqual(2);
          expect(worst.v, worst.where).toBeLessThan(1);
          expect(worst.i, worst.where).toBeLessThan(1);
        });
      }
    }
  }
});

// SILENT2 (blocker 25): a board that drives an RC line through a resistor from another of its pins and times it
// (pin_timing.ino: D12 -> 100k -> D6, 10 nF to ground). The line's own physics is right on the core in 10 us frames
// (D6 through 0.6 * v(5v) 910 us after D12 rises, classic 920, closed form 916), but what the program reads of it
// depends on the host's frames: the "wait" read 9934 ticks in 10 us frames, 12714 at 1 ms, 13004 in one run, where
// classic reads 9964-10604 and the closed form 9856; the host run's RC fall 9874 ticks (617 us) for classic's 8294-8314
// and the closed form's 8176 (511 us). Until the read sync is understood, such a board declines.
describe("SILENT2: a board timing an RC line it drives through a resistor declines (topology:board-driven-rc-read)", () => {
  const reasons = (c: SimCircuit): string[] => {
    const core = new CoreEngine();
    try {
      core.load(c);
      return [];
    } catch (error) {
      return error instanceof CoreUnsupportedError ? [...error.reasons] : [String(error)];
    } finally {
      core.dispose();
    }
  };
  const cap = (id: string, farads: number): Part => ({ id, kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: farads } }) as Part;

  it("D12 through 100k to D6 with 10 nF on it declines; the same RC from the 5V rail onto A0 still runs on the core", () => {
    const timed = boardCircuit("arduino_uno", hexOf("pin_timing"), [resistor("R", 100_000), cap("C", 1e-8)], [wire("U1", "d12", "R", "a"), wire("R", "b", "U1", "d6"), wire("U1", "d6", "C", "a"), wire("C", "b", "U1", "gnd")]);
    expect(reasons(timed)).toEqual(["topology:board-driven-rc-read:U1"]);
    const railed = boardCircuit("arduino_uno", hexOf("pin_timing"), [resistor("R", 100_000), cap("C", 1e-8)], [wire("U1", "5v", "R", "a"), wire("R", "b", "U1", "a0"), wire("U1", "a0", "C", "a"), wire("C", "b", "U1", "gnd")]);
    expect(reasons(railed)).toEqual([]);
  });
});
