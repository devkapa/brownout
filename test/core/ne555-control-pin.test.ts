/**
 * The NE555's CTL pin (pin 5). TI SLFS022K (rev. March 2026), section 4, page 3: CONT outputs 2/3 VCC and controls
 * both comparators (THRES resets above CONT, TRIG sets below half of CONT); section 6.2, page 10, draws the three
 * equal resistors from VCC to GND behind it, 5 kohm each (Philips NE/SA/SE555, 31 August 1994, page 347, R7 to R9).
 * The core stamps 5 kohm from pin 8 to pin 5 and 10 kohm from pin 5 to pin 1. Classic models none of it, so every reference here is a closed form of the drawn circuit, or
 * the core's own forced-stepped run where two exponentials meet.
 */
import { readFileSync } from "node:fs";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { coreCall, initCore } from "../../src/core/wasm.js";
import { fallingSetS, NE555_DELAYS } from "./equivalence/ne555-delays.js";
import { ne555Out, ne555StageDraw } from "./equivalence/ne555-output.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const to = (at: string, ...pins: string[]) => pins.map((p) => w(p.split(".")[0]!, p.split(".")[1]!, at.split(".")[0]!, at.split(".")[1]!));
const R = (id: string, ohms: number) => part(id, "resistor", ["a", "b"], { resistance: ohms });
const C = (id: string, farads: number) => part(id, "capacitor", ["a", "b"], { capacitance: farads });
const P8 = ["1", "2", "3", "4", "5", "6", "7", "8"];

const RA = 1000;
const RB = 10_000;
/** The core's DIS on-resistance (core/src/digital/ne555.rs, DIS_R_OHM), and what it makes of the discharge path. */
const DIS = 10;
const K = DIS / (RA + DIS);
const R_LOW = RB + (RA * DIS) / (RA + DIS);
/** The Thevenin resistance CTL shows: 5 k in parallel with 10 k. */
const R_CTL = 10_000 / 3;

type Supply = "voltage_source" | "bench_psu" | "battery_pack";
const source = (kind: Supply) => part("v", kind, ["pos", "neg"], kind === "bench_psu" ? { voltage: 5, iLimit: 1 } : { voltage: 5 });
interface Build { supply?: Supply; vs?: number; ct?: number; extra?: Component[]; wires?: SimCircuit["wires"] }

/** An astable `t` (RA, RB, CT) on a `vs` supply, with whatever `extra` parts hang on CTL. */
function astable({ supply = "voltage_source", vs = 5, ct = 100e-9, extra = [], wires = [] }: Build = {}): SimCircuit {
  const v = supply === "voltage_source" ? part("v", supply, ["pos", "neg"], { voltage: vs })
    : supply === "bench_psu" ? part("v", supply, ["pos", "neg"], { voltage: vs, iLimit: 1 })
      : part("v", supply, ["pos", "neg"], { voltage: vs });
  return {
    components: [v, part("t", "ne555", P8), R("ra", RA), R("rb", RB), C("ct", ct), ...extra],
    wires: [w("t", "8", "v", "pos"), w("t", "1", "v", "neg"), w("t", "4", "v", "pos"), w("ra", "a", "v", "pos"), w("ra", "b", "t", "7"),
      w("rb", "a", "t", "7"), w("rb", "b", "t", "6"), w("t", "2", "t", "6"), w("ct", "a", "t", "6"), w("ct", "b", "v", "neg"), ...wires],
  };
}

function run(c: SimCircuit, T: number, opts: { frame?: number; forceStepped?: boolean } = {}) {
  const e = new CoreEngine();
  e.load(c, undefined, { forceStepped: opts.forceStepped ?? false });
  e.enableTrace(true);
  const frame = opts.frame ?? T;
  for (let k = 1; (k - 1) * frame < T - 1e-15; k++) e.advance(Math.min(T, k * frame));
  const trace = e.readTrace().filter((x) => x.key === "t");
  return { e, falls: trace.filter((x) => x.value === 0).map((x) => x.t), rises: trace.filter((x) => x.value === 1).map((x) => x.t) };
}
const volts = (e: CoreEngine, comp: string, pin: string) => e.getNetV()[e.getNetIdForPin(comp, pin)!]!;
const rel = (got: number, want: number) => Math.abs((got - want) / want);

/** The astable's two half periods with THRES at `up` and TRIG at `up / 2`, from the drawn circuit and the switching delays alone:
 * each starts with the delay DIS takes, in which the capacitor goes on the way it was going. */
const halves = (vs: number, up: number, ct: number) => {
  const { resetS } = NE555_DELAYS;
  const [tauH, tauL] = [(RA + RB) * ct, R_LOW * ct];
  const setS = NE555_DELAYS.setS({ from: up / 2, to: K * vs, tauS: tauL, vs });
  const bottom = K * vs + (up / 2 - K * vs) * Math.exp(-setS / tauL);
  const top = vs + (up - vs) * Math.exp(-resetS / tauH);
  return {
    high: setS + tauH * Math.log((vs - bottom) / (vs - up)),
    low: resetS + tauL * Math.log((top - K * vs) / (up / 2 - K * vs)),
  };
};

beforeAll(async () => {
  await initCore();
});

describe("NE555 CTL: what the pin reads", () => {
  it("sits at 2/3 of the supply with nothing on it", () => {
    for (const vs of [5, 9, 12]) expect(volts(run(astable({ vs }), 1e-3).e, "t", "5")).toBeCloseTo((2 / 3) * vs, 6);
  });

  it("gives way to a load through its 3.33 kohm source resistance", () => {
    for (const load of [10_000, 1000, 100_000]) {
      const { e } = run(astable({ extra: [R("rl", load)], wires: [w("rl", "a", "t", "5"), w("rl", "b", "v", "neg")] }), 1e-3);
      expect(volts(e, "t", "5"), `${load} ohm to ground`).toBeCloseTo(((10 / 3) * load) / (load + R_CTL), 6);
    }
  });

  it("charges its bypass capacitor through the divider at power-on", () => {
    const c = 10e-9;
    const bypass = astable({ ct: 1e-6, extra: [C("cc", c)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] });
    for (const t of [10e-6, 33e-6, 100e-6, 1e-3]) {
      expect(volts(run(bypass, t).e, "t", "5"), `at ${t} s`).toBeCloseTo((10 / 3) * (1 - Math.exp(-t / (R_CTL * c))), 5);
    }
  });

  it("draws the divider's VCC / 15 kohm from the supply", () => {
    const { e } = run({ components: [part("v", "voltage_source", ["pos", "neg"], { voltage: 9 }), part("t", "ne555", P8)], wires: [w("t", "8", "v", "pos"), w("t", "1", "v", "neg"), w("t", "2", "v", "neg"), w("t", "6", "v", "neg"), w("t", "4", "v", "pos")] }, 1e-3);
    expect(Math.abs(e.getElementI().v!)).toBeCloseTo(ne555StageDraw(true, 9) + 9 / 15_000, 9);
    expect(e.getElementI().t, "elementI stays the current out of pin 3").toBeCloseTo(0, 9);
  });
});

describe("NE555 CTL: both thresholds follow it", () => {
  const cases: [string, number, Build][] = [
    ["nothing on CTL", 10 / 3, {}],
    ["2 V driven onto CTL", 2, { extra: [part("vc", "voltage_source", ["pos", "neg"], { voltage: 2 })], wires: [w("vc", "pos", "t", "5"), w("vc", "neg", "v", "neg")] }],
    ["4 V driven onto CTL", 4, { extra: [part("vc", "voltage_source", ["pos", "neg"], { voltage: 4 })], wires: [w("vc", "pos", "t", "5"), w("vc", "neg", "v", "neg")] }],
    ["10 kohm from CTL to ground", 2.5, { extra: [R("rl", 10_000)], wires: [w("rl", "a", "t", "5"), w("rl", "b", "v", "neg")] }],
    ["10 nF from CTL to ground, once charged", 10 / 3, { extra: [C("cc", 10e-9)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] }],
  ];
  for (const [name, up, build] of cases) {
    it(name, () => {
      const { falls, rises } = run(astable(build), 0.02);
      const want = halves(5, up, 100e-9);
      expect(rises.length).toBeGreaterThan(4);
      // The last whole period: a CTL capacitor has long charged by then.
      const r1 = rises.at(-1)!, r0 = rises.at(-2)!, f = falls.find((t) => t > r0)!;
      expect(rel(f - r0, want.high), `high ${f - r0} against ${want.high}`).toBeLessThan(1e-7);
      expect(rel(r1 - f, want.low), `low ${r1 - f} against ${want.low}`).toBeLessThan(1e-7);
    });
  }
});

describe("NE555 CTL: a capacitor that moves the threshold while the timing capacitor charges", () => {
  // THR and CTL both rise from 0 at power-on: the first fall is where V(THR) = 5 (1 - e^(-t/T1)) meets
  // V(CTL) = 10/3 (1 - e^(-t/T2)). TRIG's reference passes above V(TRIG) from the start, so OUT starts high.
  const T1 = (RA + RB) * 100e-9;
  const firstFall = (tau2: number) => {
    const g = (t: number) => 5 * (1 - Math.exp(-t / T1)) - (10 / 3) * (1 - Math.exp(-t / tau2));
    // g < 0 just after 0 only where CTL starts steeper; then the crossing is its one sign change.
    let lo = 1e-7, hi = 0.1;
    expect(g(lo)).toBeLessThan(0);
    for (let i = 0; i < 200; i++) (g((lo + hi) / 2) < 0 ? (lo = (lo + hi) / 2) : (hi = (lo + hi) / 2));
    return (lo + hi) / 2;
  };
  for (const cc of [10e-9, 47e-9, 100e-9, 150e-9]) {
    it(`${cc * 1e9} nF: the first fall is the two exponentials' crossing`, () => {
      const c = astable({ extra: [C("cc", cc)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] });
      const want = firstFall(R_CTL * cc);
      expect(rel(run(c, 0.01).falls[0]!, want)).toBeLessThan(1e-7);
      expect(rel(run(c, 0.01, { forceStepped: true }).falls[0]!, want), "forced stepped").toBeLessThan(1e-4);
    });
  }
  for (const supply of ["bench_psu", "battery_pack"] as const) {
    it(`on a ${supply}, every edge is where a forced-stepped run puts it`, () => {
      // A 1 uF timing capacitor: CTL leaves 0 V the steeper, so the first charge is one sweep (see the next test).
      const c = astable({ supply, ct: 1e-6, extra: [C("cc", 1e-6)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] });
      const a = run(c, 0.06), b = run(c, 0.06, { forceStepped: true });
      expect(a.falls.length).toBeGreaterThan(3);
      expect(a.falls.length).toBe(b.falls.length);
      expect(a.rises.length).toBe(b.rises.length);
      a.falls.forEach((t, i) => expect(Math.abs(t - b.falls[i]!), `fall ${i}`).toBeLessThan(1e-5));
      a.rises.forEach((t, i) => expect(Math.abs(t - b.rises[i]!), `rise ${i}`).toBeLessThan(1e-5));
    });
  }
  // Both capacitors empty and the timing one the faster: V(THR) passes V(CTL) at once, DIS holds it until V(CTL) / 2
  // passes it, and so on in cycles that scale with the time since power-on, from none. Which phase comes out is the
  // switching delay, but it must start, and run at the period the
  // settled references give.
  for (const supply of ["voltage_source", "bench_psu", "battery_pack"] as const)
    for (const forceStepped of [false, true])
      it(`starts on a ${supply} with both capacitors empty${forceStepped ? ", forced stepped" : ""}`, () => {
        const c = astable({ supply, extra: [C("cc", 1e-6)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] });
        const { rises, falls } = run(c, 0.05, { forceStepped });
        const rise = rises.filter((t) => t < falls.at(-1)!).at(-1)!;
        expect(rel(falls.at(-1)! - rise, halves(5, 10 / 3, 100e-9).high)).toBeLessThan(1e-4);
      });
  // The timing capacitor's ESR puts THR at 5 V x 1 / 11001 = 0.45 mV while CTL is still at 0 V.
  for (const forceStepped of [false, true])
    it(`powers up with its output high, no matter a millivolt of ESR on the timing capacitor${forceStepped ? ", forced stepped" : ""}`, () => {
      const c = astable({ extra: [C("cc", 10e-9)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] });
      c.components.find((x) => x.id === "ct")!.params.esr = 1;
      const { e, falls, rises } = run(c, 0.0015, { forceStepped });
      expect(e.getNetV()[e.getNetIdForPin("ct", "a")!]).toBeGreaterThan(1);
      expect(rises).toEqual([]);
      // THR starts at the ESR's share of 5 V and closes on it with (RA + RB + ESR) CT.
      expect(falls).toHaveLength(1);
      const r = RA + RB + 1;
      expect(rel(falls[0]!, r * 100e-9 * Math.log((3 * (RA + RB)) / r))).toBeLessThan(forceStepped ? 1e-4 : 1e-7);
    });
  it("powers up set where a switch holds TRIG at ground, though CTL is a millivolt from it", () => {
    const c: SimCircuit = {
      components: [part("v", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("t", "ne555", P8), C("cc", 10e-9)],
      wires: [w("t", "8", "v", "pos"), w("t", "1", "v", "neg"), w("t", "4", "v", "pos"), w("t", "2", "v", "neg"), w("t", "6", "v", "neg"), w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")],
    };
    c.components[2]!.params.esr = 1;
    const { e, rises, falls } = run(c, 1e-3);
    expect([rises, falls, e.digitalState.t]).toEqual([[], [], 1]);
  });
  it.each(["3", "4"])("a gate switching pin %s while CTL has yet to leave ground does not reset it", (pin) => {
    // The timing capacitor's ESR stands 0.45 mV over ground from the first instant, CTL's capacitor under that until
    // 45 ns. The gate's edge at some tens of nanoseconds reads the 555 again in between.
    const c = astable({ ct: 1e-6, extra: [C("cc", 100e-9), part("inv", "74hc14", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]), R("rg", 10_000)],
      wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg"), w("inv", "vcc", "v", "pos"), w("inv", "gnd", "v", "neg"), w("inv", "1a", "v", "neg"), w("inv", "1y", "rg", "a"), w("rg", "b", "t", pin)] });
    c.components.find((x) => x.id === "ct")!.params.esr = 1;
    const { falls } = run(c, 1e-3);
    expect(falls).toEqual([]);
  });
  it("is the same whatever frames it is read in", () => {
    const c = astable({ extra: [C("cc", 1e-6)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] });
    const one = run(c, 0.012), many = run(c, 0.012, { frame: 1e-4 });
    expect(many.falls.length).toBe(one.falls.length);
    one.falls.forEach((t, i) => expect(Math.abs(many.falls[i]! - t)).toBeLessThan(1e-12));
  });
});

describe("NE555 CTL: a threshold that moves past a still input", () => {
  const still = (trig: number, thr: number, cc: number): SimCircuit => ({
    components: [part("v", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("vt", "voltage_source", ["pos", "neg"], { voltage: trig }), part("vh", "voltage_source", ["pos", "neg"], { voltage: thr }), part("t", "ne555", P8), C("cc", cc)],
    wires: [w("t", "8", "v", "pos"), w("t", "1", "v", "neg"), w("t", "4", "v", "pos"), w("vt", "neg", "v", "neg"), w("vh", "neg", "v", "neg"), w("vt", "pos", "t", "2"), w("vh", "pos", "t", "6"), w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")],
  });
  it("TRIG held at 1 V sets the output when CTL / 2 climbs past it", () => {
    // THR at 5 V resets until then (V(THR) > V(CTL) throughout); TRIG wins the moment V(CTL) / 2 > 1 V.
    const { rises } = run(still(1, 5, 1e-6), 0.02);
    expect(rises.length).toBeGreaterThan(0);
    expect(rel(rises.at(-1)!, -R_CTL * 1e-6 * Math.log(1 - 2 / (10 / 3)))).toBeLessThan(1e-6);
  });
});

describe("NE555 CTL against a signal", () => {
  type Wave = (t: number, high: boolean) => number;
  /** Every OUT edge to `T` with CTL at `ctl(t)` and TRIG and THR together on `pin`, or on the astable's capacitor `ct`: the drawn waveforms scanned every `h` and each crossing bisected. */
  function edges(ctl: Wave, on: { ct: number; rb?: number } | { pin: Wave }, T: number, h: number): number[] {
    const out: number[] = [];
    let t0 = 0, v0 = 0, high = true;
    // OUT and DIS follow the flip-flop (`high`) a delay after `t0`.
    let lag = 0;
    const output = (t: number) => (t - t0 < lag ? !high : high);
    const pinAt = (t: number): number => {
      if ("pin" in on) return on.pin(t, output(t));
      const rb = on.rb ?? RB, low = rb + (RA * DIS) / (RA + DIS);
      const move = (from: number, up: boolean, dt: number) => {
        const [to, tau] = up ? [5, (RA + rb) * on.ct] : [K * 5, low * on.ct];
        return to + (from - to) * Math.exp(-dt / tau);
      };
      return output(t) === high ? move(move(v0, !high, lag), high, t - t0 - lag) : move(v0, !high, t - t0);
    };
    const past = (t: number) => (high ? pinAt(t) > ctl(t, output(t)) : pinAt(t) < ctl(t, output(t)) / 2);
    for (let a = 0; ;) {
      while (!past(a + h) && a < T) a += h;
      if (a >= T) return out.filter((t) => t <= T);
      let b = a + h;
      for (let i = 0; i < 50; i++) {
        const m = (a + b) / 2;
        if (past(m)) b = m;
        else a = m;
      }
      v0 = pinAt(b);
      a = t0 = b;
      high = !high;
      out.push(b);
      lag = NE555_DELAYS.resetS;
      if (high) {
        // TRIG against half of CTL from here on, OUT still LOW.
        lag = Infinity;
        lag = fallingSetS((dt) => 1 / 3 - (ctl(b + dt, false) / 2 - pinAt(b + dt)) / 5);
      }
    }
  }
  const sine = (offset: number, amplitude: number, f: number): Wave => (t) => offset + amplitude * Math.sin(2 * Math.PI * f * t);
  const gen = (id: string, f: number, offset: number, amplitude: number, rSource = 0, waveform = "sine") =>
    part(id, "signal_gen", ["pos", "neg"], { waveform, amplitude, offset, frequency: f, phaseDeg: 0, rSource });
  /** CTL with a source `v` behind `r` on it, beside the chip's own 3.33 V behind 3.33 kohm. */
  const behind = (r: number, v: Wave): Wave => (t, high) => (v(t, high) * R_CTL + (10 / 3) * r) / (R_CTL + r);

  function check(c: SimCircuit, want: number[], T: number, tol: number, frames = [T, T / 20, T / 200]) {
    for (const frame of frames) {
      const { falls, rises } = run(c, T, { frame });
      const got = [...falls, ...rises].sort((x, y) => x - y);
      expect(got.length, `edges in ${frame} s frames`).toBe(want.length);
      const worst = Math.max(...got.map((t, i) => Math.abs(t - want[i]!)));
      expect(worst, `worst edge, ${frame} s frames`).toBeLessThan(tol);
    }
  }

  it.each([
    // f, offset, amplitude, rSource, CT
    [100, 3.2, 0.7, 0, 100e-9],
    [700, 3.2, 0.7, 0, 100e-9],
    [5000, 3.2, 0.7, 0, 100e-9],
    [10_000, 2.8, 0.5, 0, 1e-6],
    [6968, 2.8, 1.16, 50, 0.77e-6],
    [1000, 2.8, 0.7, 600, 1e-6],
    [1000, 2.8, 0.7, 0, 1e-6],
  ])("an astable with a %d Hz sine on CTL (offset %d, amplitude %d, %d ohm, CT %d)", (f, offset, amplitude, r, ct) => {
    const T = 0.04;
    const c = astable({ ct, extra: [gen("g", f, offset, amplitude, r)], wires: [w("g", "pos", "t", "5"), w("g", "neg", "v", "neg")] });
    check(c, edges(behind(r, sine(offset, amplitude, f)), { ct }, T, Math.min(1 / f, ct * RB) / 1000), T, 1e-7);
  });

  /** The engine's triangle and its rising sawtooth, both from the bottom at t = 0. */
  const triangle = (offset: number, amplitude: number, f: number): Wave => (t) => { const x = (f * t) % 1; return offset + amplitude * (x < 0.5 ? 4 * x - 1 : 3 - 4 * x); };

  it.each([
    // f, rSource, supply: each edge is where the capacitor's exponential meets CTL's straight line.
    [30, 0, "voltage_source"],
    [30, 50, "voltage_source"],
    [2000, 0, "voltage_source"],
    [2000, 600, "voltage_source"],
    [2000, 0, "bench_psu"],
    [2000, 600, "bench_psu"],
  ] as [number, number, Supply][])("an astable with a %d Hz triangle on CTL (%d ohm) on a %s", (f, r, supply) => {
    const T = 0.04;
    const c = astable({ supply, ct: 470e-9, extra: [gen("g", f, 2.8, 0.9, r, "triangle")], wires: [w("g", "pos", "t", "5"), w("g", "neg", "v", "neg")] });
    check(c, edges(behind(r, triangle(2.8, 0.9, f)), { ct: 470e-9 }, T, 1e-6), T, 1e-7);
  });

  it.each(["triangle", "sine"].flatMap((waveform) => [100, 1000].flatMap((r) => (["voltage_source", "bench_psu", "battery_pack"] as Supply[]).map((supply) => [waveform, r, supply] as const))))("a %s on CTL behind %d ohm that climbs past a slow TRIG sets the output once, with THR over CTL, on a %s", (waveform, r, supply) => {
    // Half of CTL passes TRIG while THR still stands over CTL, and a set beats a reset. The set landed on the very voltage where the
    // two are equal: solving again with DIS let go put TRIG back a rounding above it, THR reset the chip, and so on without end.
    const [offset, amplitude, f] = [2.5, 1.5, 5000];
    const c = (kind: Supply): SimCircuit => ({
      components: [source(kind), part("t", "ne555", P8), gen("g", f, offset, amplitude, r, waveform), R("ra", 1000), R("rb", 22_000), C("ct", 3.3e-9), part("vq", "voltage_source", ["pos", "neg"], { voltage: 1.2 }), R("rq", 27_000), C("cq", 6.8e-9)],
      wires: [...to("v.pos", "t.8", "t.4", "ra.a"), ...to("v.neg", "t.1", "g.neg", "ct.b", "vq.neg", "cq.b"), ...to("t.7", "ra.b", "rb.a"), ...to("t.6", "rb.b", "ct.a"), ...to("vq.pos", "rq.a"), ...to("t.2", "rq.b", "cq.a"), ...to("t.5", "g.pos")],
    });
    const ctl = behind(r, waveform === "sine" ? sine(offset, amplitude, f) : triangle(offset, amplitude, f));
    const trig = (t: number) => 1.2 * (1 - Math.exp(-t / (27_000 * 6.8e-9)));
    for (const frame of [2e-3, 1e-5]) {
      const { rises, falls } = run(c(supply), 2e-3, { frame });
      expect(rises.length).toBeGreaterThan(3);
      for (const t of rises.filter((t) => t > 0)) expect(Math.abs(ctl(t, true) / 2 - trig(t)), `the set at ${t} s`).toBeLessThan(supply === "battery_pack" ? 2e-3 : 1e-4);
      expect(Math.abs(falls.length - rises.length)).toBeLessThan(2);
    }
  });

  it("a sine on CTL on a battery is the same in every frame", () => {
    const c = astable({ supply: "battery_pack", ct: 470e-9, extra: [gen("g", 2000, 2.8, 0.9, 50)], wires: [w("g", "pos", "t", "5"), w("g", "neg", "v", "neg")] });
    const all = [0.04, 0.002, 0.0002].map((frame) => { const { falls, rises } = run(c, 0.04, { frame }); return [...falls, ...rises].sort((x, y) => x - y); });
    expect(all[0]!.length).toBeGreaterThan(8);
    for (const other of all.slice(1)) {
      expect(other).toHaveLength(all[0]!.length);
      other.forEach((t, i) => expect(Math.abs(t - all[0]![i]!)).toBeLessThan(1e-6));
    }
  });

  it("a sine whose crest only just reaches the pin's threshold sets the output there, and one that just fails to does not", () => {
    const T = 0.02, f = 3283, ct = 850e-9, h = 1e-7;
    const want = (amplitude: number) => edges(sine(2.5, amplitude, f), { ct }, T, h);
    // The first rise jumps by most of a period where one more crest reaches the threshold: bisect the amplitude to it.
    let [short, enough] = [0.75, 0.75];
    const start = want(short)[1]!;
    while (start - want(enough)[1]! < 0.5 / f) enough += 0.002;
    short = enough - 0.002;
    while (enough - short > 1e-6) {
      const m = (short + enough) / 2;
      if (want(short)[1]! - want(m)[1]! > 0.5 / f) enough = m;
      else short = m;
    }
    for (const amplitude of [short - 5e-6, enough + 5e-6]) {
      const c = astable({ ct, extra: [gen("g", f, 2.5, amplitude)], wires: [w("g", "pos", "t", "5"), w("g", "neg", "v", "neg")] });
      check(c, want(amplitude).slice(0, 2), want(amplitude)[1]! + 1e-5, 1e-6);
    }
  });

  /** TRIG and THR together on generator `g`; `extra` on CTL. */
  const driven = (g: Component, extra: Component[], wires: SimCircuit["wires"]): SimCircuit => ({
    components: [part("v", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("t", "ne555", P8), g, ...extra],
    wires: [w("t", "8", "v", "pos"), w("t", "1", "v", "neg"), w("t", "4", "v", "pos"), w("t", "2", "t", "6"), w("g", "pos", "t", "6"), w("g", "neg", "v", "neg"), ...wires],
  });

  it.each([[60, 0.05], [1730, 0.02]])("a %d Hz sine on TRIG and THR against a CTL with 1 Mohm on it", (f, T) => {
    const c = driven(gen("g", f, 2.5, 2.4), [R("rl", 1e6)], [w("rl", "a", "t", "5"), w("rl", "b", "v", "neg")]);
    check(c, edges(behind(1e6, () => 0), { pin: sine(2.5, 2.4, f) }, T, 1 / f / 1000), T, 1e-7);
  });

  it("a 2 Hz triangle on TRIG and THR against a CTL that OUT moves through 22 kohm", () => {
    const c = driven(gen("g", 2, 2.5, 2.4, 0, "triangle"), [R("rh", 22_000)], [w("rh", "a", "t", "3"), w("rh", "b", "t", "5")]);
    const tri = triangle(2.5, 2.4, 2);
    const probe = run(c, 0.1, { frame: 0.1 }).e;
    expect(volts(probe, "t", "6"), "the triangle this test draws is the generator's").toBeCloseTo(tri(0.1, true), 6);
    check(c, edges((t, high) => behind(22_000 + ne555Out(high, 5).ohm, () => ne555Out(high, 5).v)(t, high), { pin: tri }, 1, 1e-4), 1, 1e-6);
  });

  /** A monostable: 10 k and 100 nF on THR and DIS, TRIG on its own 100 Hz generator, 10 nF on CTL. */
  const monostable = (supply: Supply, waveform: string): SimCircuit => {
    const c = astable({ supply, extra: [gen("g", 100, 2.5, 2.4, 0, waveform), C("cc", 10e-9)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg"), w("g", "neg", "v", "neg"), w("g", "pos", "t", "2"), w("t", "6", "t", "7")] });
    c.wires = c.wires.filter((x) => !(x.from_component === "t" && x.from_pin === "2") && x.from_component !== "rb");
    c.components = c.components.filter((x) => x.id !== "rb");
    c.components.find((x) => x.id === "ra")!.params!.resistance = 10_000;
    return c;
  };
  it.each([
    ["voltage_source", "triangle", 1e-7], ["voltage_source", "sine", 1e-7], ["bench_psu", "triangle", 1e-6], ["bench_psu", "sine", 1e-6], ["battery_pack", "triangle", 1e-6], ["battery_pack", "sine", 1e-6],
  ] as [Supply, string, number][])("on a %s, a TRIG apart from THR ends the pulse as its %s climbs past half of CTL", (supply, waveform, tol) => {
    // THR is over CTL by then (its capacitor passes 3.33 V at 1.1 ms, and 1.1 ms after each release), so the output falls the
    // moment TRIG lets go: the triangle at once, the sine on its way back up from its trough at 7.5 ms.
    const x = (5 / 3 - 2.5) / 2.4;
    const want = waveform === "triangle" ? ((x + 1) / 4) / 100 : (1 - Math.asin(-x) / (2 * Math.PI)) / 100;
    for (const frame of [0.02, 0.001, 1e-5]) {
      const fall = run(monostable(supply, waveform), 0.02, { frame }).falls.find((t) => t > (waveform === "triangle" ? 0 : 0.0055))!;
      expect(Math.abs(fall - want), `${frame} s frames`).toBeLessThan(tol);
    }
  });

  it.each(["voltage_source", "bench_psu"] as Supply[])("two chips on one swept CTL each keep their own edges, on a %s", (supply) => {
    const T = 0.02, r = 50, sweep = sine(2.8, 0.9, 200);
    const c = astable({ supply, extra: [gen("g", 200, 2.8, 0.9, r), part("t2", "ne555", P8), R("ra2", RA), R("rb2", 4700), C("ct2", 220e-9)],
      wires: [w("g", "pos", "t", "5"), w("g", "neg", "v", "neg"), w("t2", "5", "t", "5"), w("t2", "8", "v", "pos"), w("t2", "1", "v", "neg"), w("t2", "4", "v", "pos"),
        w("ra2", "a", "v", "pos"), w("ra2", "b", "t2", "7"), w("rb2", "a", "t2", "7"), w("rb2", "b", "t2", "6"), w("t2", "2", "t2", "6"), w("ct2", "a", "t2", "6"), w("ct2", "b", "v", "neg")] });
    // Two ladders on the net: 3.33 V behind half of 3.33 kohm.
    const ctl: Wave = (t, high) => (sweep(t, high) * (R_CTL / 2) + (10 / 3) * r) / (R_CTL / 2 + r);
    for (const frame of [T, T / 20, T / 2000]) {
      const e = new CoreEngine();
      e.load(c);
      e.enableTrace(true);
      for (let k = 1; (k - 1) * frame < T - 1e-12; k++) e.advance(Math.min(T, k * frame));
      const trace = e.readTrace().filter((x) => x.t > 0);
      for (const [id, ct, rb] of [["t", 100e-9, RB], ["t2", 220e-9, 4700]] as const) {
        const want = edges(ctl, { ct, rb }, T, 1e-7), got = trace.filter((x) => x.key === id).map((x) => x.t);
        expect(got).toHaveLength(want.length);
        expect(Math.max(...got.map((t, i) => Math.abs(t - want[i]!))), `${id}, ${frame} s frames`).toBeLessThan(supply === "voltage_source" ? 1e-7 : 2e-6);
      }
    }
  });

  it("pin 1 on a triangle of its own is read where it stands, not where the step began", () => {
    const c = astable({ ct: 180e-9, extra: [gen("gl", 1341, 0.5, 0.3, 0, "triangle"), gen("gc", 589, 2.7, 1.2, 50)], wires: [w("gl", "neg", "v", "neg"), w("gl", "pos", "t", "1"), w("gc", "neg", "v", "neg"), w("gc", "pos", "t", "5")] });
    c.wires = c.wires.filter((x) => !(x.from_component === "t" && x.from_pin === "1"));
    const all = [0.02, 0.001, 3e-6].map((frame) => { const { falls, rises } = run(c, 0.02, { frame }); return [...falls, ...rises].sort((x, y) => x - y); });
    for (const other of all) {
      expect(other).toHaveLength(all[2]!.length);
      other.forEach((t, i) => expect(Math.abs(t - all[2]![i]!)).toBeLessThan(2e-7));
    }
  });

  /** A 555 with each of pins 1, 2, 5 and 6 on a source of its own: a waveform `[f, offset, amplitude, waveform]` or a voltage. */
  type Pin = number | [number, number, number, string];
  function apart(supply: Supply, pins: { gnd: Pin; trig: Pin; thr: Pin; ctl: Pin; rCtl?: number }): { c: SimCircuit; want: (T: number) => number[] } {
    const c: SimCircuit = { components: [part("v", supply, ["pos", "neg"], { voltage: 5, ...(supply === "bench_psu" ? { iLimit: 1 } : {}) }), part("t", "ne555", P8)], wires: [w("t", "8", "v", "pos"), w("t", "4", "v", "pos")] };
    const at = (["gnd", "trig", "ctl", "thr"] as const).map((name) => {
      const p = pins[name], pin = { gnd: "1", trig: "2", ctl: "5", thr: "6" }[name];
      const r = name === "ctl" ? pins.rCtl ?? 0 : 0;
      c.components.push(typeof p === "number" ? part(name, "voltage_source", ["pos", "neg"], { voltage: p }) : gen(name, p[0], p[1], p[2], r, p[3]));
      c.wires.push(w(name, "neg", "v", "neg"), w(name, "pos", "t", pin));
      return typeof p === "number" ? () => p : (p[3] === "sine" ? sine(p[1], p[2], p[0]) : triangle(p[1], p[2], p[0]));
    });
    const [v1, trig, source, thr] = at.map((f) => (t: number) => f(t, true));
    const r = pins.rCtl ?? 0;
    const ctl = (t: number) => (source!(t) / Math.max(r, 1e-9) + 5 / 5000 + v1!(t) / 10_000) / (1 / Math.max(r, 1e-9) + 3 / 10_000);
    const next = (t: number, held: boolean) => (trig!(t) - v1!(t) < (ctl(t) - v1!(t)) / 2 ? true : thr!(t) > ctl(t) ? false : held);
    return { c, want: (T) => {
      const out: number[] = [];
      let high = next(0, true);
      for (let i = 1; i <= T / 1e-7; i++) {
        if (next(i * 1e-7, high) === high) continue;
        let lo = (i - 1) * 1e-7, hi = i * 1e-7;
        for (let k = 0; k < 40; k++) {
          const m = (lo + hi) / 2;
          if (next(m, high) !== high) hi = m;
          else lo = m;
        }
        high = !high;
        out.push(hi);
      }
      return out;
    } };
  }
  const each = (cases: [string, Parameters<typeof apart>[1]][]) => (["voltage_source", "bench_psu", "battery_pack"] as Supply[]).flatMap((supply) => cases.map(([name, pins]) => [name, supply, pins] as const));
  it.each(each([
    ["pin 1 on a triangle beside swept TRIG and CTL", { gnd: [100, 0.4, 0.3, "triangle"], ctl: [50, 3, 0.5, "sine"], thr: 4.5, trig: [200, 2.5, 2, "triangle"] }],
    ["pin 1 on a triangle, CTL steady", { gnd: [100, 0.4, 0.3, "triangle"], ctl: 3, thr: 4.5, trig: [200, 2.5, 2, "triangle"] }],
    ["pin 1 on a triangle, TRIG and THR steady", { gnd: [100, 0.4, 0.3, "triangle"], ctl: [150, 3, 0.8, "sine"], thr: 3.1, trig: 1.7 }],
    ["TRIG steady, CTL swept behind 2 kohm", { gnd: 0, ctl: [121.9, 3, 1, "sine"], rCtl: 2000, trig: 1.415, thr: [207.23, 3, 1.5, "sine"] }],
    ["TRIG and THR steady, CTL swept behind 2 kohm", { gnd: 0, ctl: [173, 3, 1, "sine"], rCtl: 2000, trig: 1.5, thr: 2.6 }],
    ["TRIG on ground, let go by pin 1", { gnd: [100, -0.4, 0.3, "triangle"], ctl: [130, 0.9, 0.7, "sine"], trig: 0, thr: 3 }],
  ]))("%s, on a %s", (_name, supply, pins) => {
    const { c, want } = apart(supply, pins);
    const T = 0.02, edges = want(T);
    expect(edges.length).toBeGreaterThan(2);
    for (const frame of [T, T / 20, T / 2000]) {
      const { falls, rises } = run(c, T, { frame });
      const got = [...falls, ...rises].filter((t) => t > 0).sort((x, y) => x - y);
      expect(got.length, `edges in ${frame} s frames`).toBe(edges.length);
      expect(Math.max(...got.map((t, i) => Math.abs(t - edges[i]!))), `worst edge, ${frame} s frames`).toBeLessThan(supply === "voltage_source" ? 1e-7 : 2e-6);
    }
  });

  it("on a battery the output flips where the pins meet, not at the end of the step after", () => {
    // The battery's rail is solved again once the step has landed, which moves both pins by nanovolts.
    const c = driven({ ...gen("g", 22.85, 1.91, 1.618, 50) }, [gen("gc", 24.04, 3.4, 0.225, 600), C("cx", 25.5e-9)],
      [w("gc", "pos", "cx", "a"), w("cx", "b", "t", "5"), w("gc", "neg", "v", "neg")]);
    c.components[0] = part("v", "battery_pack", ["pos", "neg"], { voltage: 5 });
    for (const [id, deg] of [["g", 59], ["gc", 99]] as const) c.components.find((x) => x.id === id)!.params!.phaseDeg = deg;
    const T = 0.06;
    const rises = [T, T / 60, T / 2000].map((frame) => run(c, T, { frame }).rises.filter((t) => t > 0));
    expect(rises[0]!.length).toBeGreaterThan(0);
    for (const other of rises) {
      expect(other).toHaveLength(rises[0]!.length);
      other.forEach((t, i) => expect(Math.abs(t - rises[2]![i]!)).toBeLessThan(1e-6));
    }
  });

  it.each([
    // CTL's sine: f, offset, amplitude, rSource; the pin's f
    [500, 3.2, 0.7, 0, 1730],
    [500, 3.2, 0.7, 50, 1730],
    [1000, 3.2, 0.7, 50, 100],
    [200, 3.2, 0.7, 50, 5000],
  ])("a %d Hz sine on CTL (offset %d, amplitude %d, %d ohm) against a %d Hz one on TRIG and THR", (f, offset, amplitude, r, fp) => {
    const T = 0.04;
    const c = driven(gen("g", fp, 2.5, 2.4), [gen("gc", f, offset, amplitude, r)], [w("gc", "pos", "t", "5"), w("gc", "neg", "v", "neg")]);
    check(c, edges(behind(r, sine(offset, amplitude, f)), { pin: sine(2.5, 2.4, fp) }, T, 1 / Math.max(f, fp) / 1000), T, 1e-7);
  });
});

describe("NE555 CTL, TRIG and THR each on a capacitor of its own", () => {
  it.each(["bench_psu", "battery_pack"] as Supply[])("the output switches once at each crossing on a %s, as on an ideal supply", (supply) => {
    // TRIG's square wave through 1 kohm and 24 nF; CTL settling to 2 V through 7 kohm and 1 uF; THR at 4 V. Each capacitor is a
    // partition stepped at its own pace on these supplies: read at different instants they gave a false 0.2 us pulse at 1.003 ms.
    const board = (v: Supply): SimCircuit => ({
      components: [part("v", v, ["pos", "neg"], v === "bench_psu" ? { voltage: 5, iLimit: 1 } : { voltage: 5 }), part("t", "ne555", P8), R("r2", 1000), C("c2", 24e-9), R("r5", 7000), C("c5", 1e-6), R("r6", 230), C("c6", 60e-9),
        part("g", "signal_gen", ["pos", "neg"], { waveform: "square", frequency: 400, offset: 1.3, amplitude: 1, phaseDeg: 216, rSource: 0, duty: 0.4 }), part("d5", "voltage_source", ["pos", "neg"], { voltage: 2 }), part("d6", "voltage_source", ["pos", "neg"], { voltage: 4 })],
      wires: [w("t", "8", "v", "pos"), w("t", "4", "v", "pos"), w("t", "1", "v", "neg"), w("g", "neg", "v", "neg"), w("d5", "neg", "v", "neg"), w("d6", "neg", "v", "neg"),
        w("g", "pos", "r2", "a"), w("d5", "pos", "r5", "a"), w("d6", "pos", "r6", "a"), ...([["2", "2"], ["5", "5"], ["6", "6"]] as const).flatMap(([k, p]) => [w(`r${k}`, "b", "t", p), w(`c${k}`, "a", "t", p), w(`c${k}`, "b", "v", "neg")])],
    });
    const T = 6e-3;
    const want = run(board("voltage_source"), T);
    expect(want.rises).toHaveLength(3);
    for (const frame of [T, 5e-6]) {
      const got = run(board(supply), T, { frame });
      for (const k of ["rises", "falls"] as const) {
        expect(got[k], `${k}, ${frame} s frames`).toHaveLength(want[k].length);
        got[k].forEach((t, i) => expect(Math.abs(t - want[k][i]!)).toBeLessThan(3e-6));
      }
    }
  });

  it.each(["bench_psu", "battery_pack"] as Supply[])("two chips on one CTL capacitor switch where they do on an ideal supply, on a %s", (supply) => {
    // Both chips' THR pass CTL within microseconds of each other at 7.57 ms, where each chip used to add a false pulse under a us long.
    const square = (id: string, frequency: number, offset: number, amplitude: number) => part(id, "signal_gen", ["pos", "neg"], { waveform: "square", frequency, offset, amplitude, phaseDeg: 0, rSource: 0, duty: 0.3 });
    const board = (v: Supply): SimCircuit => ({
      components: [part("v", v, ["pos", "neg"], v === "bench_psu" ? { voltage: 5, iLimit: 1 } : { voltage: 5 }), part("d5", "voltage_source", ["pos", "neg"], { voltage: 3 }), R("r5", 5000), C("c5", 1e-6), square("g", 400, 1.6, 1.4), square("h", 300, 2.5, 2),
        ...["", "1"].flatMap((n, i) => [part(`t${n}`, "ne555", P8), R(`a${i}`, 1000 + 37 * i), C(`p${i}`, 100e-9), R(`b${i}`, 10_000 + 113 * i), C(`q${i}`, 20e-9)])],
      wires: [w("d5", "neg", "v", "neg"), w("g", "neg", "v", "neg"), w("h", "neg", "v", "neg"), w("d5", "pos", "r5", "a"), w("r5", "b", "t", "5"), w("c5", "a", "t", "5"), w("c5", "b", "v", "neg"), w("t1", "5", "t", "5"),
        ...["", "1"].flatMap((n, i) => [w(`t${n}`, "8", "v", "pos"), w(`t${n}`, "4", "v", "pos"), w(`t${n}`, "1", "v", "neg"), w(`a${i}`, "a", "g", "pos"), w(`a${i}`, "b", `t${n}`, "2"), w(`p${i}`, "a", `t${n}`, "2"), w(`p${i}`, "b", "v", "neg"),
          w(`b${i}`, "a", "h", "pos"), w(`b${i}`, "b", `t${n}`, "6"), w(`q${i}`, "a", `t${n}`, "6"), w(`q${i}`, "b", "v", "neg")])],
    });
    const T = 0.01;
    const edges = (v: Supply, frame: number) => {
      const e = new CoreEngine();
      e.load(board(v));
      e.enableTrace(true);
      for (let k = 1; k <= Math.round(T / frame); k++) e.advance(k * frame);
      const trace = e.readTrace().filter((x) => x.t > 0);
      return ["t", "t1"].flatMap((key) => trace.filter((x) => x.key === key).map((x) => x.t));
    };
    const want = edges("voltage_source", T);
    expect(want).toHaveLength(8);
    for (const frame of [T, 1e-5]) {
      const got = edges(supply, frame);
      expect(got, `${frame} s frames`).toHaveLength(8);
      got.forEach((t, i) => expect(Math.abs(t - want[i]!)).toBeLessThan(5e-6));
    }
  });

  it.each(["bench_psu", "battery_pack"] as Supply[])("chips sharing one CTL capacitor settle in a few steps on a %s", (supply) => {
    // Four chips, every source steady. Each took the others through a step of its own at every step: 9.8 s for this 1.5 ms.
    const chips = [0, 1, 2, 3];
    const c: SimCircuit = {
      components: [part("v", supply, ["pos", "neg"], supply === "bench_psu" ? { voltage: 5, iLimit: 1 } : { voltage: 5 }), ...([["d5", 3], ["d2", 2.5], ["d6", 2]] as const).map(([id, voltage]) => part(id, "voltage_source", ["pos", "neg"], { voltage })), R("r5", 5000), C("c5", 1e-6),
        ...chips.flatMap((i) => [part(`t${i}`, "ne555", P8), R(`a${i}`, 1000 + 37 * i), C(`p${i}`, 100e-9), R(`b${i}`, 10_000 + 113 * i), C(`q${i}`, 20e-9)])],
      wires: [w("d5", "neg", "v", "neg"), w("d2", "neg", "v", "neg"), w("d6", "neg", "v", "neg"), w("d5", "pos", "r5", "a"), w("r5", "b", "t0", "5"), w("c5", "a", "t0", "5"), w("c5", "b", "v", "neg"),
        ...chips.flatMap((i) => [w(`t${i}`, "8", "v", "pos"), w(`t${i}`, "4", "v", "pos"), w(`t${i}`, "1", "v", "neg"), w(`t${i}`, "5", "t0", "5"), w(`a${i}`, "a", "d2", "pos"), w(`a${i}`, "b", `t${i}`, "2"), w(`p${i}`, "a", `t${i}`, "2"), w(`p${i}`, "b", "v", "neg"),
          w(`b${i}`, "a", "d6", "pos"), w(`b${i}`, "b", `t${i}`, "6"), w(`q${i}`, "a", `t${i}`, "6"), w(`q${i}`, "b", "v", "neg")])],
    };
    const e = new CoreEngine();
    e.load(c);
    const steps = () => coreCall((x) => x.bo_engine_stat((e as unknown as { _handle: number })._handle, 10));
    const before = steps();
    e.advance(1.5e-3);
    expect(steps() - before).toBeLessThan(5000);
    expect(steps() - before).toBeGreaterThan(10);
  });

  it.each(["voltage_source", "bench_psu", "battery_pack"] as Supply[])("a pin that turned back at its last crossing is read where it is now, beside a settled CTL, on a %s", (supply) => {
    // TRIG follows OUT through 1.26 kohm and 1.73 nF, so it turns round on half of CTL as OUT goes high. THR meets CTL 7 us
    // later: read with TRIG as it stood at its own crossing, the output stayed high and the clock stopped.
    const [ra, rb, rt, ct, ctr] = [1436, 3037, 1265, 226e-9, 1.734e-9];
    const c: SimCircuit = {
      components: [source(supply), part("t", "ne555", P8), R("ra", ra), R("rb", rb), C("ct", ct), C("cc", 2e-9), R("rt", rt), C("ctr", ctr)],
      wires: [...to("v.pos", "t.8", "t.4", "ra.a"), ...to("v.neg", "t.1", "ct.b", "cc.b", "ctr.b"), ...to("t.7", "ra.b", "rb.a"), ...to("t.6", "rb.b", "ct.a"), ...to("t.5", "cc.a"), ...to("t.3", "rt.a"), ...to("rt.b", "t.2", "ctr.a")],
    };
    const T = 1.4e-3;
    const want = run(c, T, { forceStepped: true });
    expect(want.falls.length).toBeGreaterThan(15);
    for (const frame of [T, T / 97]) {
      const got = run(c, T, { frame });
      for (const k of ["rises", "falls"] as const) {
        expect(got[k], `${k}, ${frame} s frames`).toHaveLength(want[k].length);
        got[k].forEach((t, i) => expect(Math.abs(t - want[k][i]!), `${k} ${i}`).toBeLessThan(1e-6));
      }
    }
  });
});

describe("NE555 CTL joined with what drives TRIG and THR", () => {
  // CTL on 10 nF and TRIG and THR on 100 nF behind a part a hub rail's or a sliding chip's own circuit cannot hold. Only the
  // chip's comparators join the two, so the part loads, and every edge is where an ideal supply puts it.
  const thermistor = (id: string, beta: number) => part(id, "thermistor", ["a", "b"], { rNominal: 10_000, beta, dissipationFactor: 0.007, thermalTau: 0.02 });
  const L = (id: string, henries: number) => part(id, "inductor", ["a", "b"], { inductance: henries, dcr: 0 });
  const supplyOf = (supply: Supply): Component => part("v", supply, ["pos", "neg"], supply === "bench_psu" ? { voltage: 5, iLimit: 1 } : { voltage: 5 });
  const square = part("g", "signal_gen", ["pos", "neg"], { waveform: "square", frequency: 200, offset: 2.2, amplitude: 1.8, phaseDeg: 0, rSource: 0, duty: 0.4 });
  /** `feeder` (its `a` on the square wave, its far end on TRIG and THR); `rs`, `cs`: the chip's supply through a resistor onto a capacitor. */
  const board = (supply: Supply, feeder: Component[], { rs = 0, cs = 0, load = 1000 } = {}): SimCircuit => {
    const last = feeder[feeder.length - 1]!.id;
    return {
      components: [supplyOf(supply), part("t", "ne555", P8), C("cc", 10e-9), square, ...feeder, C("ct", 100e-9), R("ro", load), ...(rs ? [R("rs", rs)] : []), ...(cs ? [C("cs", cs)] : [])],
      wires: [w("t", "1", "v", "neg"), w("t", "4", "t", "8"), w("cc", "a", "t", "5"), w("cc", "b", "v", "neg"), w("g", "neg", "v", "neg"), w("g", "pos", feeder[0]!.id, "a"), ...(feeder.length === 2 ? [w(feeder[0]!.id, "b", last, "a")] : []),
        w(last, "b", "t", "6"), w("t", "2", "t", "6"), w("ct", "a", "t", "6"), w("ct", "b", "v", "neg"), w("ro", "a", "t", "3"), w("ro", "b", "v", "neg"),
        ...(rs ? [w("rs", "a", "v", "pos"), w("rs", "b", "t", "8")] : [w("t", "8", "v", "pos")]), ...(cs ? [w("cs", "a", "t", "8"), w("cs", "b", "v", "neg")] : [])],
    };
  };
  const T = 0.02;
  const edgesOf = (c: SimCircuit, frame: number, options: { noRailShortcut?: boolean } = {}) => {
    const e = new CoreEngine();
    e.load(c, undefined, options);
    e.enableTrace(true);
    for (let k = 1; k <= Math.round(T / frame); k++) e.advance(k * frame);
    expect(e.lastAdvanceFailure).toBeFalsy();
    return e.readTrace().filter((x) => x.t > 0).map((x) => ({ key: x.key, up: x.value === 1, t: x.t }));
  };
  const same = (got: ReturnType<typeof edgesOf>, want: ReturnType<typeof edgesOf>, within: number, what: string) => {
    expect(got.map((x) => `${x.key} ${x.up}`), what).toEqual(want.map((x) => `${x.key} ${x.up}`));
    got.forEach((x, i) => expect(Math.abs(x.t - want[i]!.t), `${what}, edge ${i}`).toBeLessThan(within));
  };

  it.each(["bench_psu", "battery_pack"] as Supply[])("a thermistor from a source of its own charges TRIG and THR beside a bypassed CTL, on a %s", (supply) => {
    // beta 0: a plain 10 kohm, whose capacitor's voltage is known. This board did not load.
    const c = (beta: number): SimCircuit => ({
      components: [supplyOf(supply), part("t", "ne555", P8), C("cc", 10e-9), part("d", "voltage_source", ["pos", "neg"], { voltage: 3 }), thermistor("th", beta), C("ct", 1e-6), R("ro", 1000)],
      wires: [w("t", "8", "v", "pos"), w("t", "4", "v", "pos"), w("t", "1", "v", "neg"), w("cc", "a", "t", "5"), w("cc", "b", "v", "neg"), w("d", "neg", "v", "neg"), w("d", "pos", "th", "a"), w("th", "b", "t", "6"), w("t", "2", "t", "6"),
        w("ct", "a", "t", "6"), w("ct", "b", "v", "neg"), w("ro", "a", "t", "3"), w("ro", "b", "v", "neg")],
    });
    for (const t of [2e-3, 10e-3, 30e-3]) {
      const { e } = run(c(0), t);
      expect(Math.abs(volts(e, "t", "6") - 3 * (1 - Math.exp(-t / 0.01))), `TRIG at ${t} s`).toBeLessThan(1e-3);
      expect(volts(e, "t", "5"), `CTL at ${t} s`).toBeCloseTo(10 / 3, 4);
    }
    expect(run(c(3950), 1e-3).e.lastAdvanceFailure).toBeFalsy();
  });

  const feeds: [string, Component[]][] = [["a thermistor", [thermistor("f", 3950)]], ["an inductor", [L("f", 0.5), R("fr", 10_000)]]];
  for (const [name, feeder] of feeds) {
    for (const supply of ["bench_psu", "battery_pack"] as Supply[]) {
      for (const noRailShortcut of [false, true]) {
        it(`${name} into TRIG and THR on a ${supply}${noRailShortcut ? ", the rail solved as a node" : ""}`, () => {
          const want = edgesOf(board("voltage_source", feeder), T);
          expect(want).toHaveLength(8);
          for (const frame of [T, 1e-4]) same(edgesOf(board(supply, feeder), frame, { noRailShortcut }), want, 1e-6, `${frame} s frames`);
        });
      }
    }
    it(`${name} into TRIG and THR of a chip supplied through a resistor onto a capacitor`, () => {
      const want = edgesOf(board("voltage_source", feeder, { rs: 100, cs: 1e-6 }), 1e-5);
      expect(want.length).toBeGreaterThan(7);
      for (const supply of ["voltage_source", "bench_psu"] as Supply[]) same(edgesOf(board(supply, feeder, { rs: 100, cs: 1e-6 }), T), want, 1e-6, supply);
    });
  }

  it("a chip held at its minimum supply by its own load reads a thermistor and an inductor as it does a resistor", () => {
    // 300 ohm from the supply and 300 ohm on OUT: the chip switches itself on and off at 4.05 V while OUT is high. The thermistor (beta 0)
    // and the inductor (1 uH) are no more than the 10 kohm.
    const options = { rs: 300, load: 300 };
    const want = edgesOf(board("voltage_source", [R("f", 10_000)], options), T);
    expect(want.length).toBeGreaterThan(6);
    for (const supply of ["voltage_source", "bench_psu", "battery_pack"] as Supply[]) {
      for (const feeder of [[thermistor("f", 0)], [L("f", 1e-6), R("fr", 10_000)]]) same(edgesOf(board(supply, feeder, options), T), want, 1e-6, `${feeder[0]!.kind}, ${supply}`);
    }
  });

  it("an inductor ringing against TRIG's capacitor is met at every crossing, in frames of any length", () => {
    // 0.5 H and 100 nF ring at 712 Hz between 0 and 8 V, crossing both thresholds several times in a half period of the square wave.
    const c = board("voltage_source", [L("f", 0.5)]);
    const omega = 1 / Math.sqrt(0.5 * 100e-9);
    const over = (t: number) => 4 * (1 - Math.cos(omega * t)) - (10 / 3) * (1 - Math.exp(-t / (R_CTL * 10e-9)));
    let [lo, hi] = [150e-6, 500e-6];
    expect(over(lo) < 0 && over(hi) > 0).toBe(true);
    while (hi - lo > 1e-12) over((lo + hi) / 2) > 0 ? (hi = (lo + hi) / 2) : (lo = (lo + hi) / 2);
    const want = edgesOf(c, 1e-5);
    expect(want).toHaveLength(25);
    expect(Math.abs(want[0]!.t - lo)).toBeLessThan(1e-8);
    for (const frame of [T, 1e-3, 1e-4]) same(edgesOf(c, frame), want, 1e-7, `${frame} s frames`);
  });

  it.each(["bench_psu", "battery_pack"] as Supply[])("a transistor into the TRIG of a second chip that shares CTL, on a %s", (supply) => {
    // The transistor's chip has an ideal supply, the other the hub's. On the battery each solve of the rail used to wait for the transistor's.
    const c = (v: Supply): SimCircuit => ({
      components: [supplyOf(v), part("vb", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("t", "ne555", P8), part("u", "ne555", P8), C("cc", 10e-9), square, R("rb", 10_000), R("rc", 10_000), part("q", "bjt_npn", ["c", "b", "e"]), C("cq", 100e-9), R("r1", 10_000), C("c1", 100e-9)],
      wires: [w("t", "8", "v", "pos"), w("t", "4", "v", "pos"), w("t", "1", "v", "neg"), w("u", "8", "vb", "pos"), w("u", "4", "vb", "pos"), w("u", "1", "v", "neg"), w("vb", "neg", "v", "neg"), w("t", "5", "u", "5"), w("cc", "a", "t", "5"), w("cc", "b", "v", "neg"), w("g", "neg", "v", "neg"),
        w("g", "pos", "rb", "a"), w("rb", "b", "q", "b"), w("q", "e", "v", "neg"), w("rc", "a", "vb", "pos"), w("rc", "b", "q", "c"), w("cq", "a", "q", "c"), w("cq", "b", "v", "neg"), w("u", "2", "q", "c"), w("u", "6", "q", "c"),
        w("g", "pos", "r1", "a"), w("r1", "b", "t", "6"), w("t", "2", "t", "6"), w("c1", "a", "t", "6"), w("c1", "b", "v", "neg")],
    });
    const want = edgesOf(c("voltage_source"), T);
    expect(new Set(want.map((x) => x.key))).toEqual(new Set(["t", "u"]));
    const began = performance.now();
    same(edgesOf(c(supply), T), want, 1e-6, supply);
    // 0.1 s; it was 15 s.
    expect(performance.now() - began).toBeLessThan(3000);
  });

  it("a ring that has died away no longer shortens the steps, in frames shorter than its period", () => {
    // 0.5 H, 1 kohm and 100 nF: 700 Hz, down to 1/e in 1 ms. The 20 Hz square wave's edges are at 20, 50 and 70 ms.
    const c = board("voltage_source", [L("f", 0.5), R("rd", 1000)]);
    c.components = c.components.map((x) => (x.id === "g" ? { ...x, params: { ...x.params, frequency: 20 } } : x));
    const e = new CoreEngine();
    e.load(c);
    const steps = () => coreCall((x) => x.bo_engine_stat((e as unknown as { _handle: number })._handle, 10));
    const over = (from: number, to: number) => {
      e.advance(from * 1e-3);
      const before = steps();
      for (let ms = from + 1; ms <= to; ms++) e.advance(ms * 1e-3);
      return (steps() - before) / (to - from);
    };
    const [rings, still] = [over(20, 22), over(40, 49)];
    expect(rings).toBeGreaterThan(4);
    expect(still).toBeLessThanOrEqual(1);
    expect(over(50, 52)).toBeGreaterThan(4);
  });

  it.each(["bench_psu", "battery_pack"] as Supply[])("two chips on one CTL switch alike whichever is listed first, on a %s", (supply) => {
    // `u` stands on the rail itself (pin 1 on 5 V, 12 V on pin 8), which has CTL stepped; `t` is an astable whose own pair, both sides
    // reading the rail, was judged exact before that. `rv` takes what `u` puts on the rail, more than `t` draws. (With `u`'s pin 1 on a free node its divider has CTL stepped from the start.)
    const c = (v: Supply, first: "t" | "u"): SimCircuit => ({
      components: [supplyOf(v), part("v12", "voltage_source", ["pos", "neg"], { voltage: 12 }), ...(first === "t" ? ["t", "u"] : ["u", "t"]).map((id) => part(id, "ne555", P8)), C("cc", 100e-9), R("ra", RA), R("rb", RB), C("ct", 100e-9), R("rk", 1000), R("rl", 2200), R("rv", 1000)],
      wires: [w("v12", "neg", "v", "neg"), w("t", "8", "v", "pos"), w("t", "4", "v", "pos"), w("t", "1", "v", "neg"), w("ra", "a", "v", "pos"), w("ra", "b", "t", "7"), w("rb", "a", "t", "7"), w("rb", "b", "t", "6"), w("t", "2", "t", "6"), w("ct", "a", "t", "6"), w("ct", "b", "v", "neg"),
        w("u", "8", "v12", "pos"), w("u", "4", "v12", "pos"), w("u", "1", "v", "pos"), w("u", "5", "t", "5"), w("cc", "a", "t", "5"), w("cc", "b", "v", "neg"), w("rk", "a", "t", "5"), w("rk", "b", "u", "2"), w("u", "6", "u", "2"), w("rl", "a", "t", "5"), w("rl", "b", "v", "neg"), w("rv", "a", "v", "pos"), w("rv", "b", "v", "neg")],
    });
    const want = edgesOf(c("voltage_source", "t"), T);
    expect(want).toHaveLength(23);
    const partitions = (["t", "u"] as const).map((first) => {
      const e = new CoreEngine();
      e.load(c(supply, first));
      return [0, 2, 15].map((stat) => coreCall((x) => x.bo_engine_stat((e as unknown as { _handle: number })._handle, stat)));
    });
    expect(partitions[0], "partitions with t first and with u first").toEqual(partitions[1]);
    for (const first of ["t", "u"] as const) for (const frame of [T, 1e-4]) same(edgesOf(c(supply, first), frame), want, 1e-6, `${first} first, ${frame} s frames`);
  });
});

describe("NE555 CTL with pin 1 off ground", () => {
  const supplied = (supply: Supply): Component => part("v", supply, ["pos", "neg"], supply === "bench_psu" ? { voltage: 5, iLimit: 1 } : { voltage: 5 });
  const wave = (id: string, waveform: string, frequency: number, offset: number, amplitude: number) => part(id, "signal_gen", ["pos", "neg"], { waveform, frequency, offset, amplitude, phaseDeg: 0, rSource: 0 });

  it.each(["voltage_source", "bench_psu"] as Supply[])("an astable whose pin 1 takes its supply under the chip's minimum and back runs on from there, on a %s", (supply) => {
    // CTL held at 3 V. Pin 1's crest (1.1 V at 5.15 ms) leaves the chip 3.9 V, under the 4.05 V it works from, for 1.1 ms.
    const c: SimCircuit = {
      components: [supplied(supply), part("t", "ne555", P8), wave("g1", "triangle", 97, 0.4, 0.7), part("dc", "voltage_source", ["pos", "neg"], { voltage: 3 }), R("ra", 3000), R("rb", 10_000), C("ct", 30e-9)],
      wires: [w("t", "8", "v", "pos"), w("t", "4", "v", "pos"), w("g1", "neg", "v", "neg"), w("g1", "pos", "t", "1"), w("dc", "neg", "v", "neg"), w("dc", "pos", "t", "5"),
        w("ra", "a", "v", "pos"), w("ra", "b", "t", "7"), w("rb", "a", "t", "7"), w("rb", "b", "t", "6"), w("t", "2", "t", "6"), w("ct", "a", "t", "6"), w("ct", "b", "v", "neg")],
    };
    const T = 0.01;
    const back = (1 / 97) * (0.5 + 0.15 / 2.8);
    const [one, ...others] = [T, T / 10, T / 1000].map((frame) => run(c, T, { frame }));
    // Output low when power went, it is low when power is back, and CT falls from near VCC to half of CTL first.
    expect(one!.falls.some((t) => Math.abs(t - back) < 1e-8)).toBe(true);
    const set = one!.rises.find((t) => t > back)!;
    const v1 = (t: number) => 0.4 + 0.7 * (3 - 4 * 97 * t);
    const until = run(c, back - 1e-9).e;
    let vc = volts(until, "t", "6");
    const dt = (set - back) / 20_000;
    for (let k = 0; k < 20_000; k++) {
      const vd = (5 / 3000 + vc / 10_000 + v1(back + (k + 0.5) * dt) / DIS) / (1 / 3000 + 1 / 10_000 + 1 / DIS);
      vc += (dt * (vd - vc)) / (10_000 * 30e-9);
    }
    expect(Math.abs(vc - (3 + v1(set)) / 2), "CT at the set, against half of CTL").toBeLessThan(2e-3);
    for (const other of others) {
      expect(other.falls).toHaveLength(one!.falls.length);
      expect(other.rises).toHaveLength(one!.rises.length);
      other.rises.forEach((t, i) => expect(Math.abs(t - one!.rises[i]!)).toBeLessThan(1e-6));
    }
  });

  it.each(["voltage_source", "bench_psu"] as Supply[])("a few ohms under pin 1 move the thresholds of a swept CTL by the chip's own current through them, on a %s", (supply) => {
    const board = (ohms: number): SimCircuit => ({
      components: [supplied(supply), part("t", "ne555", P8), wave("g1", "sine", 97, 0.1, 0.4), wave("gc", "sine", 311, 3, 0.8), part("d2", "voltage_source", ["pos", "neg"], { voltage: 1.55 }), part("d6", "voltage_source", ["pos", "neg"], { voltage: 3.05 }), R("r1", ohms)],
      wires: [w("t", "8", "v", "pos"), w("t", "4", "v", "pos"), w("g1", "neg", "v", "neg"), w("g1", "pos", "r1", "a"), w("r1", "b", "t", "1"), w("gc", "neg", "v", "neg"), w("gc", "pos", "t", "5"),
        w("d2", "neg", "v", "neg"), w("d2", "pos", "t", "2"), w("d6", "neg", "v", "neg"), w("d6", "pos", "t", "6")],
    });
    const T = 0.03;
    const sine = (offset: number, amplitude: number, f: number, t: number) => offset + amplitude * Math.sin(2 * Math.PI * f * t);
    for (const ohms of [0.05, 0.5, 2, 10]) {
      const { e, rises, falls } = run(board(ohms), T, { frame: T / 600 });
      expect(e.lastAdvanceFailure, `${ohms} ohm`).toBeFalsy();
      // THR is over CTL there too. OUT high draws 1 mA less, which takes pin 1 and TRIG's reference back down: with ohms enough
      // the chip resets and sets again, a delay each way, until CTL has carried the reference clear of that.
      const last = (t: number) => Math.max(0, ...rises.filter((x) => x < t), ...falls.filter((x) => x < t));
      const first = rises.filter((t) => t - last(t) > 1e-4);
      expect(first, `${ohms} ohm`).toHaveLength(9);
      expect(falls, `${ohms} ohm`).toHaveLength(rises.length);
      // TRIG stands at (CTL + pin 1) / 2 there, which gives pin 1; its height over the generator is what the chip, OUT low, draws there.
      for (const t of first) {
        const drop = 2 * 1.55 - sine(3, 0.8, 311, t) - sine(0.1, 0.4, 97, t);
        const [ctl, low] = [sine(3, 0.8, 311, t), sine(0.1, 0.4, 97, t)];
        expect(rel(drop / ohms, ne555StageDraw(false, 5 - low) + (ctl - low) / 10_000), `${ohms} ohm`).toBeLessThan(0.02);
      }
    }
  });
});

describe("NE555 CTL at power-on beside the timing capacitor's ESR", () => {
  const supplies = ["voltage_source", "bench_psu", "battery_pack"] as Supply[];
  const withUid = (c: Component, catalogUid: string): Component => ({ ...c, catalogUid });

  it.each(supplies)("the breadboard computer's four 555s load and run on a %s", (supply) => {
    // The clock module's astable (U1), monostable (U2) and bistable (U3) and the display's astable (U39), as the app sends them: its
    // catalog gives each capacitor 1 ohm and 10 Mohm. U1's 1 ohm behind 2 kohm puts THR 2.5 mV over an empty CTL.
    const cap = (id: string, farads: number) => withUid(C(id, farads), "capacitor");
    const c: SimCircuit = {
      components: [part("v", supply, ["pos", "neg"], supply === "bench_psu" ? { voltage: 5, iLimit: 1 } : { voltage: 5 }), ...["U1", "U2", "U3", "U39"].map((id) => withUid(part(id, "ne555", P8), "ne555")),
        R("R1", 1000), R("R2", 1000), cap("C2", 1e-6), cap("C1", 10e-9), R("R4", 1000), R("R5", 1e6), cap("C4", 1e-6), cap("C3", 10e-9), R("R7", 1000), R("R8", 1000), cap("C5", 10e-9), R("R84", 1000), R("R85", 15_000), withUid(C("C7", 100e-9), "cap-ceramic"), cap("C6", 10e-9)],
      wires: [...to("v.pos", "U1.8", "U1.4", "R1.a", "U2.8", "U2.4", "R4.a", "R5.a", "U3.8", "R7.a", "R8.a", "U39.8", "U39.4", "R84.a"), ...to("v.neg", "U1.1", "C2.b", "C1.b", "U2.1", "C4.b", "C3.b", "U3.1", "U3.6", "C5.b", "U39.1", "C7.b", "C6.b"),
        ...to("U1.7", "R1.b", "R2.a"), ...to("U1.6", "R2.b", "U1.2", "C2.a"), ...to("U1.5", "C1.a"), ...to("U2.2", "R4.b"), ...to("U2.6", "U2.7", "R5.b", "C4.a"), ...to("U2.5", "C3.a"),
        ...to("U3.2", "R7.b"), ...to("U3.4", "R8.b"), ...to("U3.5", "C5.a"), ...to("U39.7", "R84.b", "R85.a"), ...to("U39.6", "R85.b", "U39.2", "C7.a"), ...to("U39.5", "C6.a")],
    };
    for (const frame of [1 / 60, 1e-4]) {
      const e = new CoreEngine();
      e.load(c);
      e.enableTrace(true);
      for (let k = 1; k <= Math.round(0.05 / frame); k++) e.advance(k * frame);
      const flips = (key: string) => e.readTrace().filter((x) => x.key === key && x.t > 0);
      expect(e.lastAdvanceFailure ?? null).toBeNull();
      // Set at power-on and until THR first reaches CTL: no pulse for the counters behind the clock.
      for (const [key, r, farads] of [["U1", 2000, 1e-6], ["U39", 16_000, 100e-9]] as const) {
        const first = flips(key)[0]!;
        expect(first.value, `${key}'s first change`).toBe(0);
        expect(rel(first.t, r * farads * Math.log(3))).toBeLessThan(2e-3);
      }
      expect(flips("U1").length).toBeGreaterThan(40);
      expect(flips("U3")).toEqual([]);
    }
  });

  // [RA, RB, CT, its ESR, CTL's capacitor, its ESR]: the drop on THR from 2.5 mV to 91 mV, CTL from 3 us to 33 ms behind it.
  const drops = [[1000, 1000, 1e-6, 1, 10e-9, 0], [1000, 1000, 1e-6, 1, 10e-9, 1], [1000, 1000, 1e-6, 1, 10e-6, 0], [500, 500, 10e-6, 10, 10e-9, 0], [330, 220, 1e-6, 10, 1e-9, 0], [330, 220, 1e-6, 10, 100e-9, 5]] as const;
  it.each(drops)("a %d and %d ohm astable on %d F with %d ohm in it powers up set, with %d F and %d ohm on CTL", (ra, rb, ct, esr, cc, ecc) => {
    const c = astable({ extra: [C("cc", cc)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] });
    for (const [id, params] of [["ra", { resistance: ra }], ["rb", { resistance: rb }], ["ct", { capacitance: ct, esr }], ["cc", { capacitance: cc, esr: ecc }]] as const) Object.assign(c.components.find((x) => x.id === id)!.params, params);
    // THR against CTL, both from empty: where the first passes the second (by 0.2 V while CTL is under that).
    const [r, rk] = [ra + rb + esr, R_CTL + ecc];
    const over = (t: number) => {
      const ctl = (10 / 3) * (1 - (R_CTL / rk) * Math.exp(-t / (rk * cc)));
      return 5 * (1 - ((ra + rb) / r) * Math.exp(-t / (r * ct))) - ctl - (ctl < 0.2 ? 0.2 : 0);
    };
    let t = 0;
    const step = Math.min(r * ct, rk * cc) / 1e4;
    while (over(t) < 0) t += step;
    for (const [supply, options] of [["voltage_source", {}], ["voltage_source", { forceStepped: true }], ["bench_psu", {}], ["bench_psu", { noRailShortcut: true }], ["battery_pack", {}]] as const) {
      const e = new CoreEngine();
      e.load({ ...c, components: c.components.map((x) => (x.id === "v" ? part("v", supply, ["pos", "neg"], supply === "bench_psu" ? { voltage: 5, iLimit: 1 } : { voltage: 5 }) : x)) }, undefined, options);
      e.enableTrace(true);
      e.advance(3 * r * ct);
      const first = e.readTrace().find((x) => x.key === "t" && x.t > 0)!;
      const at = `${supply} ${JSON.stringify(options)}`;
      expect(e.lastAdvanceFailure ?? null, at).toBeNull();
      expect(first.value, at).toBe(0);
      expect(rel(first.t, t), at).toBeLessThan(supply === "battery_pack" ? 1e-2 : 1e-3);
    }
  });
});

describe("NE555 CTL under 0.2 V, where a reset waits", () => {
  /** The changes of `t`'s output to `T`, with `close` thrown at `at`. */
  const flips = (c: SimCircuit, T: number, { frame = T, at = T, close = "", ...options }: { frame?: number; at?: number; close?: string; forceStepped?: boolean; noRailShortcut?: boolean } = {}) => {
    const e = new CoreEngine();
    e.load(c, undefined, options);
    e.enableTrace(true);
    for (const [from, until] of [[0, at], [at, T]] as const) {
      for (let k = 1; from + (k - 1) * frame < until - 1e-15; k++) e.advance(Math.min(until, from + k * frame));
      if (until < T) e.setParams([{ componentId: close, params: { closed: 1 } }]);
    }
    expect(e.lastAdvanceFailure ?? null).toBeNull();
    return { e, changes: e.readTrace().filter((x) => x.key === "t" && x.t > 0).map((x) => [x.t, x.value] as const) };
  };

  it.each(["voltage_source", "bench_psu", "battery_pack"] as Supply[])("does not latch a THR that is high only while a load settles, on a %s", (supply) => {
    // Two inverters from ground: THR is 0 V, and 5 V in the pass before the second has read the first.
    const inverters = part("u", "74hc04", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]);
    for (const trig of ["v.pos", "v.neg"]) {
      const c: SimCircuit = {
        components: [source(supply), part("t", "ne555", P8), inverters, C("cc", 10e-9)],
        wires: [...to("v.pos", "t.8", "t.4", "u.vcc"), ...to(trig, "t.2"), ...to("v.neg", "t.1", "u.gnd", "u.1a", "cc.b"), ...to("u.1y", "u.2a"), ...to("u.2y", "t.6"), ...to("t.5", "cc.a")],
      };
      for (const options of [{}, { forceStepped: true }]) {
        const { e, changes } = flips(c, 1e-3, options);
        expect(changes, `TRIG on ${trig}`).toEqual([]);
        expect(e.digitalState.t, `TRIG on ${trig}`).toBe(1);
      }
    }
  });

  it("resets where THR passes CTL, though CTL falls under 0.2 V within the same step", () => {
    // THR climbs to 0.3 V, a diode beside it for small steps; a switch pulls CTL to 0.143 V.
    const [ct, cc, rsw, vthr] = [100e-9, 57.7e-9, 150, (5 * 3) / 50];
    const c: SimCircuit = {
      components: [source("voltage_source"), part("t", "ne555", P8), R("r1", 47_000), R("r2", 3000), C("ct", ct), C("cc", cc), part("sw", "switch", ["a", "b"], { closed: 0 }), R("rsw", rsw), part("d", "diode", ["anode", "cathode"])],
      wires: [...to("v.pos", "t.8", "t.4", "t.2", "r1.a"), ...to("v.neg", "t.1", "ct.b", "cc.b", "rsw.b", "r2.b", "d.cathode"), ...to("t.6", "ct.a", "r1.b", "r2.a", "d.anode"), ...to("t.5", "cc.a", "sw.a"), ...to("sw.b", "rsw.a")],
    };
    for (const at of [281e-6, 288e-6]) {
      const thr = (t: number) => vthr * (1 - Math.exp(-t / (2820 * ct)));
      const [r, end, top] = [1 / (1 / R_CTL + 1 / rsw), (10 / 3 / R_CTL) / (1 / R_CTL + 1 / rsw), (10 / 3) * (1 - Math.exp(-at / (R_CTL * cc)))];
      let t = at;
      while (thr(t) < end + (top - end) * Math.exp(-(t - at) / (r * cc))) t += 1e-9;
      for (const frame of [5e-3, 1e-5, 1e-6]) {
        const { changes } = flips(c, 5e-3, { frame, at, close: "sw" });
        expect(changes.map((x) => x[1]), `${at} s, ${frame} s frames`).toEqual([0]);
        expect(Math.abs(changes[0]![0] - t), `${at} s, ${frame} s frames`).toBeLessThan(0.3e-6);
      }
    }
  });

  // CTL's 10 nF is pulled to 0.097 V by 100 ohm from 50 us on, or still charges through 3.33 kohm, when RST passes 0.5 V.
  it.each([["held low by a switch", 100e-9, 10e-9], ["still charging", 10e-9, 1e-6], ["at the start of its charge", 1e-9, 10e-6]] as const)("sets as RST is released with TRIG on ground and CTL %s, whatever the frame", (_, cr, cc) => {
    const c: SimCircuit = {
      components: [source("voltage_source"), part("t", "ne555", P8), C("cc", cc), part("sw", "switch", ["a", "b"], { closed: 0 }), R("rsw", 100), R("rr", 10_000), C("cr", cr)],
      wires: [...to("v.pos", "t.8", "rr.a"), ...to("v.neg", "t.1", "t.2", "t.6", "cc.b", "rsw.b", "cr.b"), ...to("t.5", "cc.a", "sw.a"), ...to("sw.b", "rsw.a"), ...to("t.4", "rr.b", "cr.a")],
    };
    const release = 10_000 * cr * Math.log(5 / 4.5);
    // CTL has to have left ground by 1 mV (CTL_RESOLUTION_V): with 10 uF and 1 nF that is later.
    const left = R_CTL * cc * -Math.log(1 - 1e-3 / (10 / 3));
    for (const options of [{}, { frame: 1e-6 }, { forceStepped: true }, { noRailShortcut: true }]) {
      const { changes } = flips(c, 1e-3, { ...options, ...(cr === 100e-9 ? { at: 50e-6, close: "sw" } : {}) });
      expect(changes.map((x) => x[1]), JSON.stringify(options)).toEqual([1]);
      expect(rel(changes[0]![0], Math.max(release, left)), JSON.stringify(options)).toBeLessThan(1e-3);
    }
  });

  it("sets a second 555 again whose TRIG the first pulls to half of the CTL they share", () => {
    // OUT LOW is under half of 0.2 V: both reset as CTL gets there, and TRIG is under its reference once the first's OUT has followed.
    const c: SimCircuit = {
      components: [source("voltage_source"), part("t0", "ne555", P8), part("t", "ne555", P8), C("cc", 100e-9), R("r", 10_000), C("c", 21e-9)],
      wires: [...to("v.pos", "t0.8", "t0.4", "t0.2", "t.8", "t.4", "r.a"), ...to("v.neg", "t0.1", "t.1", "cc.b", "c.b"), ...to("t.5", "t0.5", "cc.a"), ...to("t0.3", "t.2"), ...to("t.6", "t0.6", "r.b", "c.a")],
    };
    const left = (R_CTL / 2) * 100e-9 * -Math.log(1 - 0.2 / (10 / 3));
    for (const [supply, options] of [["voltage_source", {}], ["voltage_source", { frame: 1e-6 }], ["voltage_source", { forceStepped: true }], ["bench_psu", {}], ["bench_psu", { noRailShortcut: true }], ["battery_pack", {}]] as const) {
      const { e, changes } = flips({ ...c, components: [source(supply), ...c.components.slice(1)] }, 1e-3, options);
      const at = `${supply} ${JSON.stringify(options)}`;
      expect(e.digitalState.t, at).toBe(1);
      const [reset, set] = changes.map(([t]) => t - left);
      expect(changes, at).toHaveLength(2);
      expect(Math.abs(reset!), at).toBeLessThan(0.15e-6);
      expect(Math.abs(set! - reset! - NE555_DELAYS.resetS), at).toBeLessThan(0.01e-6);
    }
  });

  it("resets a THR that waits as CTL leaves 0.2 V, though CTL climbs past it within the same step", () => {
    // CTL is held at 0.143 V by a switch, THR waits at 0.22 V as the switch opens. The rail solved as a node takes 10 us steps.
    const c: SimCircuit = {
      components: [source("bench_psu"), part("t", "ne555", P8), R("ra", 9825), R("rb", 9825), C("ct", 421.6e-9), C("cc", 44.4e-9), part("sw", "switch", ["a", "b"], { closed: 1 }), R("rsw", 150)],
      wires: [...to("v.pos", "t.8", "t.4", "t.2", "ra.a"), ...to("v.neg", "t.1", "ct.b", "cc.b", "rsw.b"), ...to("ra.b", "rb.a"), ...to("t.6", "rb.b", "ct.a"), ...to("t.5", "cc.a", "sw.a"), ...to("sw.b", "rsw.a")],
    };
    const [low, open] = [(5 / 5000) / (1 / R_CTL + 1 / 150), 380e-6];
    const left = open - R_CTL * 44.4e-9 * Math.log((10 / 3 - 0.2) / (10 / 3 - low));
    for (const options of [{}, { noRailShortcut: true }, { forceStepped: true }]) {
      const e = new CoreEngine();
      e.load(c, undefined, options);
      e.enableTrace(true);
      e.advance(open);
      e.setParams([{ componentId: "sw", params: { closed: 0 } }]);
      for (let k = 1; k <= 20; k++) e.advance(open + k * 10e-6);
      const changes = e.readTrace().filter((x) => x.key === "t" && x.t > 0);
      expect(changes.map((x) => x.value), JSON.stringify(options)).toEqual([0]);
      expect(Math.abs(changes[0]!.t - left), JSON.stringify(options)).toBeLessThan(0.05e-6);
    }
  });

  it.each([1e-6, 20e-6, 1e-4, 1e-3])("resets as CTL leaves 0.2 V on a battery with 3 ohm under pin 1, in %d s frames", (frame) => {
    const c: SimCircuit = {
      components: [source("battery_pack"), part("t", "ne555", P8), part("t1", "ne555", P8), C("cc", 100e-9), C("cd", 100e-9), R("r", 14_050), C("ct", 22e-9), R("rg", 3)],
      wires: [...to("v.pos", "t.8", "t.4", "t.2", "r.a", "t1.8", "t1.4"), ...to("v.neg", "cc.b", "cd.b", "ct.b", "rg.b"), ...to("rg.a", "t.1", "t1.1"), ...to("cc.a", "t.5"), ...to("cd.a", "t1.5"), ...to("t.6", "r.b", "ct.a"), ...to("t.3", "t1.2", "t1.6")],
    };
    const { changes } = flips(c, 1e-3, { frame });
    expect(changes[0]![1]).toBe(0);
    // CTL charges from 0 V to 0.2 V over pin 1, where one chip's OUT is high and the other's low.
    const pin1 = 3 * (ne555StageDraw(true, 5) + ne555StageDraw(false, 5));
    expect(rel(changes[0]![0], -R_CTL * 100e-9 * Math.log(1 - (0.2 + pin1) / ((10 + pin1) / 3)))).toBeLessThan(5e-3);
  });
});

describe("NE555 CTL tied to ground", () => {
  it("holds the output low: 0 V is the upper threshold, and nothing is below half of it", () => {
    const c = astable({ wires: [w("t", "5", "t", "1")] });
    const { e, rises, falls } = run(c, 0.02);
    expect(rises).toEqual([]);
    // Set at power-on, it resets once THR stands 0.2 V over a CTL that has not left ground (README point 14).
    expect(falls).toHaveLength(1);
    expect(rel(falls[0]!, -(RA + RB) * 100e-9 * Math.log(1 - 0.2 / 5))).toBeLessThan(1e-3);
    expect(e.digitalState.t).toBe(0);
    expect(volts(e, "t", "3")).toBeLessThan(0.11);
  });
  it("the same on a supply that sags (fixture 40 as it was first wired)", () => {
    const c = JSON.parse(readFileSync(new URL("../fixtures/core/40-ne555-cross-partition-moving-supply.sim.json", import.meta.url), "utf8")) as SimCircuit;
    c.wires.push(w("vcc", "neg", "u1", "5"));
    const e = new CoreEngine();
    e.load(c);
    e.enableTrace(true);
    e.advance(0.33);
    expect(e.digitalState.u1).toBe(0);
    expect(e.readTrace().filter((x) => x.key === "u1" && x.value === 1)).toEqual([]);
  });
});
