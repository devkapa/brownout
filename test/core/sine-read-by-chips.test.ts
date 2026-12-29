/**
 * SINECHIP1 (release blocker 24): a `signal_gen` sine read by a chip through passive parts. The reader's node sits in
 * a stepped partition whose crossings are found by the sign of its distance from each threshold at a step's two
 * ends (core/src/solve/stepped.rs `find_crossing`), and nothing cut a step at the sine's extrema, so a step spanning
 * a peak and a trough (a 2 ms step, or a frame of whole periods) crossed each threshold twice and showed none: the
 * 74LS161 counted 2 of 21 rises in one 20.3 ms frame and 1 at 1 ms frames. Every reader here counts a 74LS161 off
 * the reader's output, on the core at three frame sizes (one frame, 1/60 s, 1 ms) against classic stepped at 1 us
 * (R172): the count, and every `qa` edge within 5 us of classic's (classic's own sample is 1 us, and its outputs'
 * analog transition reaches the 1.5 V level it is sampled at 2-4 us after the core's digital instant). The other
 * periodic shapes run beside the sine on the same readers. A 74HC04's own edges are held to the sine's closed-form
 * crossing of its 3.5 V threshold.
 *
 * A CD4017 CLOCK is held to the closed-form crossings of its Schmitt threshold (below, ITEM1B). Not covered, with
 * the reason: an Arduino external interrupt (attachInterrupt; the
 * first interrupt after the attach differs under a triangle too). A 555 loaded with TRIG and THR above 2/3 of its
 * supply is held to its datasheet instead (ITEM1B): its output starts low, so nothing clocks the counter; classic
 * seeds that output high at its load and falls a step later, clocking the counter once (a known classic limit).
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { type SimCircuit, SimEngine } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import "../setup/register-mcu-modules.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const R = (id: string, ohms: number) => part(id, "resistor", ["a", "b"], { resistance: ohms });
const HC = ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"];
const LS161 = ["/clr", "clk", "a", "b", "c", "d", "enp", "gnd", "/load", "ent", "qd", "qc", "qb", "qa", "rco", "vcc"];
const P8 = ["1", "2", "3", "4", "5", "6", "7", "8"];
const PCINT = readFileSync(join(__dirname, "../sim/engine/__fixtures__/pcint_b.hex"), "utf-8");

/** The generator `gen` through `rg` into `reader`, whose output clocks the 74LS161 `u`. */
function circuit(gen: Record<string, number | string>, reader: string): SimCircuit {
  const comps: Component[] = [part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("gen", "signal_gen", ["pos", "neg"], gen), R("rg", reader === "bjt" ? 10_000 : 1000), part("u", "74ls161", LS161)];
  const wires = [w("gen", "neg", "vcc", "neg"), w("gen", "pos", "rg", "a"), w("u", "gnd", "vcc", "neg"), w("u", "vcc", "vcc", "pos"),
    ...["/clr", "/load", "enp", "ent"].map((p) => w("u", p, "vcc", "pos")), ...["a", "b", "c", "d"].map((p) => w("u", p, "vcc", "neg"))];
  const supply = (id: string, v: string, g: string) => wires.push(w(id, v, "vcc", "pos"), w(id, g, "vcc", "neg"));
  if (reader === "74hc14" || reader === "74hc04" || reader === "rc-74hc14") {
    comps.push(part("g", reader.replace("rc-", ""), HC));
    supply("g", "vcc", "gnd");
    wires.push(w("rg", "b", "g", "1a"), w("g", "1y", "u", "clk"));
    if (reader === "rc-74hc14") comps.push(part("c", "capacitor", ["a", "b"], { capacitance: 22e-9 })), wires.push(w("c", "a", "g", "1a"), w("c", "b", "vcc", "neg"));
  } else if (reader === "74ls161") {
    wires.push(w("rg", "b", "u", "clk"));
  } else if (reader === "lm393" || reader === "lm358") {
    // A comparator against half the supply; the LM393's open collector pulled up.
    comps.push(part("k", reader, P8), R("d1", 10_000), R("d2", 10_000));
    supply("k", "8", "4");
    wires.push(w("rg", "b", "k", "3"), w("d1", "a", "vcc", "pos"), w("d1", "b", "k", "2"), w("d2", "a", "k", "2"), w("d2", "b", "vcc", "neg"), w("k", "1", "u", "clk"));
    if (reader === "lm393") comps.push(R("pu", 10_000)), wires.push(w("pu", "a", "vcc", "pos"), w("pu", "b", "k", "1"));
  } else if (reader === "ne555") {
    // The 555 as a Schmitt trigger: TRIG and THR tied, read at 1/3 and 2/3 of the supply.
    comps.push(part("t", "ne555", P8));
    supply("t", "8", "1");
    wires.push(w("t", "4", "vcc", "pos"), w("rg", "b", "t", "2"), w("rg", "b", "t", "6"), w("t", "3", "u", "clk"));
  } else if (reader === "bjt") {
    comps.push(part("q", "bjt_npn", ["c", "b", "e"]), R("rc", 1000));
    wires.push(w("rg", "b", "q", "b"), w("q", "e", "vcc", "neg"), w("rc", "a", "vcc", "pos"), w("rc", "b", "q", "c"), w("q", "c", "u", "clk"));
  } else if (reader === "nmos") {
    comps.push(part("m", "nmos", ["d", "g", "s"]), R("rd", 1000));
    wires.push(w("rg", "b", "m", "g"), w("m", "s", "vcc", "neg"), w("rd", "a", "vcc", "pos"), w("rd", "b", "m", "d"), w("m", "d", "u", "clk"));
  } else if (reader === "uno-pcint") {
    // pcint_b: each pin change on D8 toggles D7.
    comps.push({ id: "uno", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((pin) => ({ id: pin.id })), params: { vcc: 5, hex: PCINT, usb_power: 1 } } as Component);
    wires.push(w("uno", "gnd", "vcc", "neg"), w("rg", "b", "uno", "d8"), w("uno", "d7", "u", "clk"));
  } else {
    throw new Error(`no reader ${reader}`);
  }
  return { components: comps, wires };
}

const BASE = { frequency: 1000, amplitude: 2.5, offset: 2.5, rSource: 0 };
const SHAPES: Record<string, Record<string, number | string>> = {
  sine: { ...BASE, waveform: "sine" },
  "sine, phase and delay": { ...BASE, waveform: "sine", phaseDeg: 37, delay: 0.0023 },
  triangle: { ...BASE, waveform: "triangle" },
  ramp: { ...BASE, waveform: "ramp" },
  square: { ...BASE, waveform: "square" },
  pulse: { ...BASE, waveform: "pulse" },
  noise: { ...BASE, waveform: "noise" },
};

/** Classic at 1 us: the count, and the instants `qa` is first seen past 1.5 V either way. */
function classic(c: SimCircuit, T: number): { count: number; qa: number[] } {
  const ref = new SimEngine();
  ref.load(c);
  const net = ref.getNetIdForPin("u", "qa")!;
  const qa: number[] = [];
  let was: boolean | undefined;
  while (ref.simTime < T - 1e-12) {
    ref.step(1e-6);
    const high = ref.getNetV()[net]! > 1.5;
    if (was !== undefined && high !== was) qa.push(ref.simTime);
    was = high;
  }
  return { count: (ref.getIcState("u") as { count: number }).count, qa };
}

function core(c: SimCircuit, T: number, frame: number): { count: number; trace: { t: number; key: string; value: number }[] } {
  const e = new CoreEngine();
  e.load(c);
  e.enableTrace(true);
  e.clearTrace();
  for (let t = 0; t < T - 1e-12; ) e.advance((t = Math.min(T, t + frame)));
  return { count: (e.getIcState("u") as { count: number }).count, trace: e.readTrace() };
}

function agrees(reader: string, shape: string, T: number) {
  const c = circuit(SHAPES[shape]!, reader);
  const ref = classic(c, T);
  expect(ref.qa.length, "classic counts something").toBeGreaterThan(10);
  for (const frame of [T, 1 / 60, 1e-3]) {
    const got = core(c, T, frame);
    const qa = got.trace.filter((x) => x.key === "u/qa").map((x) => x.t);
    // EDGELOAD3 (release blocker 37, coordinator ruling): a reader output already high when the 74LS161 gets power
    // is a level, not a clock edge, so the count is the clock's rises after the load, mod 16, from the power-on 0;
    // QA toggles on each (SN74LS161A SDLS060: synchronous 4-bit binary counter, counts on CLK's positive transition).
    // Classic counted that level as a rise at its load (QA high from the load, every edge after it the opposite way,
    // its count one more: 15 cases, ship-logs/edgeload3/sine-probe.log), a classic limit.
    expect(got.count, `${reader} ${shape}, frames of ${frame}: count`).toBe(qa.length % 16);
    expect(qa.length, `${reader} ${shape}, frames of ${frame}: qa edges`).toBe(ref.qa.length);
    qa.forEach((t, i) => expect(Math.abs(t - ref.qa[i]!), `${reader} ${shape}, frames of ${frame}: qa edge ${i} at ${t} vs ${ref.qa[i]}`).toBeLessThan(5e-6));
  }
}

beforeAll(async () => {
  await initCore();
});

describe("a sine read by a chip input counts as classic does", () => {
  for (const reader of ["74hc14", "74hc04", "74ls161", "rc-74hc14", "lm393", "lm358", "ne555", "bjt", "nmos"]) {
    // The 555 runs the sine from phase 0 only: loaded with TRIG and THR above 2/3 of the supply (the 37 degree
    // phase's 4.0 V), classic clocks the counter once at the load, which the datasheet rules out (below).
    const shapes = reader === "74hc14" || reader === "74ls161" ? Object.keys(SHAPES) : reader === "ne555" ? ["sine"] : ["sine", "sine, phase and delay"];
    for (const shape of shapes) {
      it(`${reader}, ${shape}`, () => agrees(reader, shape, 0.0203));
    }
  }
  it("uno pin-change interrupt, sine", () => agrees("uno-pcint", "sine", 0.1));

  it("a 74HC04's edges are the sine's closed-form crossings of its 3.5 V threshold", () => {
    // 2.5 + 2.5 sin(2 pi 1000 t) = 3.5 at asin(0.4) and pi - asin(0.4), each period; the output follows them.
    const omega = 2 * Math.PI * 1000;
    for (const frame of [0.0203, 1 / 60, 1e-3]) {
      const edges = core(circuit(SHAPES.sine!, "74hc04"), 0.0203, frame).trace.filter((x) => x.key === "g/1y").map((x) => x.t);
      expect(edges.length, `frames of ${frame}`).toBe(41);
      edges.forEach((t, i) => {
        const k = Math.floor(i / 2);
        const root = (i % 2 === 0 ? Math.asin(0.4) : Math.PI - Math.asin(0.4)) / omega + k / 1000;
        expect(t - root, `frames of ${frame}: edge ${i} at ${t}, root ${root}`).toBeGreaterThanOrEqual(0);
        expect(t - root, `frames of ${frame}: edge ${i} at ${t}, root ${root}`).toBeLessThan(100e-9);
      });
    }
  });
});

// ITEM1B (release blocker 28c). Reference: TI NE555 datasheet SLFS022K (rev. March 2026), section 6.4, Table 6-1
// (page 13): RESET above its maximum, TRIGGER above 1/3 VCC and THRESHOLD above 2/3 VCC give OUTPUT low (discharge
// on). So a 555 powered up with TRIG and THR tied at 3.997 V of 5 V (or a sine loaded at 37 degrees, 4.0 V) starts
// low and nothing clocks the 74LS161 on its OUT until TRIG falls under 1/3 VCC. Classic seeds OUT high at its load
// (4.9 V) and falls 1 us later, so its counter reads 1: a known classic limit, not followed.
describe("a 555 loaded with TRIG and THR above 2/3 of its supply starts low (TI SLFS022K Table 6-1)", () => {
  const dc = { ...BASE, waveform: "dc", offset: 3.997, amplitude: 0 };
  for (const frame of [0.0203, 1 / 60, 1e-3]) {
    it(`a DC 3.997 V, frames of ${frame}: OUT low from the load, the counter never clocked`, () => {
      const e = new CoreEngine();
      e.load(circuit(dc, "ne555"));
      expect(e.getNetV()[e.getNetIdForPin("t", "3")!]!, "OUT at the load").toBeLessThan(0.5);
      for (let t = 0; t < 0.0203 - 1e-12; ) e.advance((t = Math.min(0.0203, t + frame)));
      expect(e.getNetV()[e.getNetIdForPin("t", "3")!]!, "OUT at 20.3 ms").toBeLessThan(0.5);
      expect((e.getIcState("u") as { count: number }).count).toBe(0);
    });
  }
  it("a sine loaded at 37 degrees (4.0 V): OUT low, no count before TRIG first falls under 1/3 VCC (0.45 ms)", () => {
    const e = new CoreEngine();
    e.load(circuit({ ...BASE, waveform: "sine", phaseDeg: 37 }, "ne555"));
    expect(e.getNetV()[e.getNetIdForPin("t", "3")!]!, "OUT at the load").toBeLessThan(0.5);
    e.advance(0.3e-3);
    expect(e.getNetV()[e.getNetIdForPin("t", "3")!]!, "OUT at 0.3 ms").toBeLessThan(0.5);
    expect((e.getIcState("u") as { count: number }).count).toBe(0);
    // Classic, as a second comparison only: low once it has taken one step.
    const ref = new SimEngine();
    ref.load(circuit(dc, "ne555"));
    ref.step(1e-6);
    expect(ref.getNetV()[ref.getNetIdForPin("t", "3")!]!, "classic OUT after its first step").toBeLessThan(0.5);
  });
});

// ITEM1B (release blocker 28a): a CD4017 CLOCK through 1k, with its per-pin Schmitt read (CD4017C). Reference: the
// closed-form rising crossings of its 2.9 V threshold (re-armed under 1.9 V, the 5 V stand-in pair) by the input
// waveform; every Q rise lands on one, at 3 frame sizes. (Classic, at 1 us, lands 1-2 us late: its step.)
describe("a CD4017 CLOCK advances at the closed-form crossings of its Schmitt threshold", () => {
  const CD4017 = ["q5", "q1", "q0", "q2", "q6", "q7", "q3", "gnd", "q8", "q4", "q9", "co", "clkinh", "clk", "reset", "vcc"];
  const T = 0.0203;
  const shapes: [string, Record<string, number | string>, (t: number) => number][] = [
    ["triangle", { ...BASE, waveform: "triangle" }, (t) => { const p = (t % 1e-3) / 1e-3; return 2.5 + 2.5 * (p < 0.5 ? -1 + 4 * p : 3 - 4 * p); }],
    ["sine", { ...BASE, waveform: "sine" }, (t) => 2.5 + 2.5 * Math.sin(2 * Math.PI * 1000 * t)],
  ];
  for (const [name, gen, f] of shapes) {
    const roots: number[] = [];
    let armed = f(0) < 2.9;
    for (let t = 1e-8; t < T; t += 1e-8) {
      if (f(t) < 1.9) armed = true;
      if (armed && f(t - 1e-8) < 2.9 && f(t) >= 2.9) {
        let [lo, hi] = [t - 1e-8, t];
        for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (f(m) >= 2.9) hi = m; else lo = m; }
        roots.push(hi);
        armed = false;
      }
    }
    for (const frame of [T, 1 / 60, 1e-3]) {
      it(`${name}, frames of ${frame}`, () => {
        const c: SimCircuit = { components: [part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("gen", "signal_gen", ["pos", "neg"], gen), R("rg", 1000), part("j", "cd4017", CD4017)],
          wires: [w("gen", "neg", "vcc", "neg"), w("gen", "pos", "rg", "a"), w("j", "vcc", "vcc", "pos"), w("j", "gnd", "vcc", "neg"), w("rg", "b", "j", "clk"), w("j", "clkinh", "vcc", "neg"), w("j", "reset", "vcc", "neg")] };
        const e = new CoreEngine();
        e.load(c);
        e.enableTrace(true);
        e.clearTrace();
        for (let t = 0; t < T - 1e-12; ) e.advance((t = Math.min(T, t + frame)));
        const rises = e.readTrace().filter((x) => /^j\/q\d$/.test(x.key) && x.value > 0.5).map((x) => x.t);
        expect(roots.length).toBe(21);
        expect(rises.length).toBe(roots.length);
        rises.forEach((t, i) => expect(Math.abs(t - roots[i]!), `rise ${i} at ${t}, crossing ${roots[i]}`).toBeLessThan(100e-9));
        expect((e.getIcState("j") as { count: number }).count).toBe(roots.length % 10);
      });
    }
  }
});
