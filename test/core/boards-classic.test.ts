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
import { CoreEngine } from "../../src/core/engine.js";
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
}

function runBoth(circuit: SimCircuit, steps: number): Run {
  const classic = new SimEngine();
  classic.load(circuit);
  const core = new CoreEngine();
  core.load(circuit);
  const out: Run = { classic: [], core: [], core0: core };
  for (let i = 1; i <= steps; i++) {
    classic.step(H);
    core.advance(i * H);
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
            // millis()-timed, but written from the same loop: a loop whose branches saw an input at a different time
            // (the core at the read's cycle, classic at the step end) can move the write by a few cycles, across a
            // step boundary either way. Mostly one classic step later.
            lags.forEach((lag, e) => expect([0, 1, 2], `${pin} edge ${e}: lags ${lags.join(" ")}`).toContain(lag));
            expect(lags.filter((lag) => lag === 1).length, `${pin} lags ${lags.join(" ")}`).toBeGreaterThanOrEqual(0.8 * lags.length);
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
