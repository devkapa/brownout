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
import { initCore } from "../../src/core/wasm.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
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
    // OUT's own idle current is 0.1 V / 20 ohm of headroom split against 9 V (NE555 point 7).
    const f = 1 - 0.1 / 9;
    const idle = (9 * f * (1 - f)) / 20;
    expect(Math.abs(e.getElementI().v!)).toBeCloseTo(idle + 9 / 15_000, 9);
    expect(e.getElementI().t, "elementI stays the current out of pin 3").toBeCloseTo(0, 9);
  });
});

describe("NE555 CTL: both thresholds follow it", () => {
  /** The astable's two half periods with THRES at `up` and TRIG at `up / 2`, from the drawn circuit alone. */
  const halves = (vs: number, up: number, ct: number) => ({
    high: (RA + RB) * ct * Math.log((vs - up / 2) / (vs - up)),
    low: R_LOW * ct * Math.log((up - K * vs) / (up / 2 - K * vs)),
  });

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
  // comparator's delay in a real part and undefined in the ideal one, but it must start, and run at the period the
  // settled references give.
  for (const supply of ["voltage_source", "bench_psu", "battery_pack"] as const)
    for (const forceStepped of [false, true])
      it(`starts on a ${supply} with both capacitors empty${forceStepped ? ", forced stepped" : ""}`, () => {
        const c = astable({ supply, extra: [C("cc", 1e-6)], wires: [w("cc", "a", "t", "5"), w("cc", "b", "v", "neg")] });
        const { rises, falls } = run(c, 0.05, { forceStepped });
        const rise = rises.filter((t) => t < falls.at(-1)!).at(-1)!;
        expect(rel(falls.at(-1)! - rise, Math.LN2 * T1)).toBeLessThan(1e-4);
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

describe("NE555 CTL driven by a signal", () => {
  /** Every OUT edge to `T` with CTL at `ctl(t)`: exact exponentials between edges, the crossing bisected. */
  function edges(ctl: (t: number) => number, ct: number, T: number): number[] {
    const out: number[] = [];
    let t0 = 0, v0 = 0, high = true;
    while (true) {
      const [to, tau] = high ? [5, (RA + RB) * ct] : [K * 5, R_LOW * ct];
      const past = (t: number) => {
        const v = to + (v0 - to) * Math.exp(-(t - t0) / tau);
        return high ? v - ctl(t) : ctl(t) / 2 - v;
      };
      let a = t0;
      const h = tau / 2000;
      while (past(a + h) <= 0 && a < T) a += h;
      if (a >= T) return out;
      let b = a + h;
      for (let i = 0; i < 60; i++) {
        const m = (a + b) / 2;
        if (past(m) > 0) b = m;
        else a = m;
      }
      v0 = to + (v0 - to) * Math.exp(-(b - t0) / tau);
      t0 = b;
      high = !high;
      out.push(b);
    }
  }

  it.each([["slower than the timer", 100], ["as fast as the timer", 700], ["faster than it", 5000]])("a sine %s moves both thresholds", (_, f) => {
    const [offset, amplitude, T] = [3.2, 0.7, 0.02];
    const { e, falls, rises } = run(astable({
      extra: [part("g", "signal_gen", ["pos", "neg"], { waveform: "sine", amplitude, offset, frequency: f, phaseDeg: 0, rSource: 0 })],
      wires: [w("g", "pos", "t", "5"), w("g", "neg", "v", "neg")],
    }), T);
    const want = edges((t) => offset + amplitude * Math.sin(2 * Math.PI * f * t), 100e-9, T);
    const got = [...falls, ...rises].sort((x, y) => x - y);
    expect(got).toHaveLength(want.length);
    const worst = Math.max(...got.map((t, i) => Math.abs(t - want[i]!)));
    expect(worst, `worst edge ${worst} s`).toBeLessThan(1e-9);
    expect(volts(e, "t", "5")).toBeCloseTo(offset + amplitude * Math.sin(2 * Math.PI * f * T), 9);
  });
});

describe("NE555 CTL tied to ground", () => {
  it("holds the output low: 0 V is the upper threshold, and nothing is below half of it", () => {
    const c = astable({ wires: [w("t", "5", "t", "1")] });
    const { e, rises } = run(c, 0.02);
    expect(rises).toEqual([]);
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
