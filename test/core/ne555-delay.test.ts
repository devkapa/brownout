import { beforeAll, describe, expect, it } from "vitest";
import type { Circuit } from "../../src/circuit/types.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { NE555_DELAYS, figure8S } from "./equivalence/ne555-delays.js";
import { ne555Out } from "./equivalence/ne555-output.js";

beforeAll(async () => {
  await initCore();
});

const { setS, resetS: T_RESET } = NE555_DELAYS;
const VS = 5;

type Part = { id: string; kind: string; pins: { id: string }[]; params: Record<string, unknown> };
const P = (id: string, kind: string, pins: string[], params: Record<string, unknown> = {}): Part => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const R = (id: string, resistance: number) => P(id, "resistor", ["a", "b"], { resistance });
const C = (id: string, capacitance: number) => P(id, "capacitor", ["a", "b"], { capacitance });
const chip = (id: string) => P(id, "ne555", ["1", "2", "3", "4", "5", "6", "7", "8"]);
const W = (...n: string[]) =>
  n.slice(1).map((x) => {
    const [a, b] = [n[0]!.split("."), x.split(".")];
    return { from_component: a[0]!, from_pin: a[1]!, to_component: b[0]!, to_pin: b[1]! };
  });
const circuit = (components: Part[], wires: ReturnType<typeof W>[]) => ({ components, wires: wires.flat() }) as unknown as Circuit;

/** The instants the flip-flop changes at, over `tEnd` in `frames` parts. */
function flips(c: Circuit, tEnd: number, frames = 1): number[] {
  const e = new CoreEngine();
  e.load(c);
  e.enableTrace(true);
  for (let k = 1; k <= frames; k++) e.advance((k * tEnd) / frames);
  expect(e.lastAdvanceFailure ?? null).toBeNull();
  const out = e.readTrace().filter((x) => x.key === "t" && x.t > 0).map((x) => x.t);
  e.dispose();
  return out;
}

/** A capacitor's pin: where it heads with the output HIGH and LOW, and how fast. */
type Pin = { high: [volts: number, tau: number]; low: [volts: number, tau: number] };

/** The first `count` flips of a 555 from the exponentials and the delays
 * alone, with no engine: the flip-flop answers its comparators at once (set
 * before reset), and OUT and DIS follow a set's delay or T_RESET later unless it has
 * gone back by then. Both capacitors start empty, the output HIGH. */
function model(thr: Pin, trig: Pin, count: number): number[] {
  const [upper, lower] = [(2 / 3) * VS, (1 / 3) * VS];
  const out: number[] = [];
  let [t, vThr, vTrig, output, latch] = [0, 0, 0, true, true];
  let above = false; // THR over its reference
  let below = true; // TRIG under its own
  let pending: { at: number; to: boolean } | null = null;
  const until = (v: number, [to, tau]: [number, number], ref: number, rising: boolean) =>
    (rising ? v <= ref && to > ref : v >= ref && to < ref) ? tau * Math.log((to - v) / (to - ref)) : Infinity;
  while (out.length < count) {
    const [h, g] = output ? [thr.high, trig.high] : [thr.low, trig.low];
    const dThr = until(vThr, h, upper, !above);
    const dTrig = until(vTrig, g, lower, below);
    const dOut = pending ? pending.at - t : Infinity;
    const d = Math.min(dThr, dTrig, dOut);
    if (d === Infinity) break;
    t += d;
    vThr = d === dThr ? upper : h[0] + (vThr - h[0]) * Math.exp(-d / h[1]);
    vTrig = d === dTrig ? lower : g[0] + (vTrig - g[0]) * Math.exp(-d / g[1]);
    if (d === dOut) {
      output = pending!.to;
      pending = null;
      continue;
    }
    if (d === dThr) above = !above;
    if (d === dTrig) below = !below;
    const want = below ? true : above ? false : latch;
    if (want === latch) continue;
    latch = want;
    out.push(t);
    pending = latch === output ? null : { at: t + (latch ? setS({ from: lower, to: g[0], tauS: g[1], vs: VS }) : T_RESET), to: latch };
  }
  return out;
}

/** `c` behind `r` from `v`, with the engine's shunt of 1e-12 S on every node. */
const behind = (v: number, r: number, c: number): [number, number] => [v / (1 + 1e-12 * r), (r * c) / (1 + 1e-12 * r)];
/** Off OUT through `r`. */
const fromOut = (r: number, c: number): Pin => {
  const [up, down] = [ne555Out(true, VS), ne555Out(false, VS)];
  return { high: behind(up.v, r + up.ohm, c), low: behind(down.v, r + down.ohm, c) };
};
/** The timing capacitor of an astable: DIS is 10 ohm to ground. */
const timing = (ra: number, rb: number, c: number): Pin => ({ high: behind(VS, ra + rb, c), low: behind((VS * 10) / (ra + 10), rb + (ra * 10) / (ra + 10), c) });

const power = [W("v.pos", "t.8", "t.4"), W("v.neg", "t.1")];
const supply = P("v", "voltage_source", ["pos", "neg"], { voltage: VS });
const oneResistor = (r: number, c: number) => circuit([supply, chip("t"), R("r", r), C("c", c)], [...power, W("t.3", "r.a"), W("r.b", "t.2", "t.6", "c.a"), W("v.neg", "c.b")]);
const astable = (ra: number, rb: number, c: number) =>
  circuit([supply, chip("t"), R("ra", ra), R("rb", rb), C("c", c)], [...power, W("v.pos", "ra.a"), W("t.7", "ra.b", "rb.a"), W("rb.b", "t.2", "t.6", "c.a"), W("v.neg", "c.b")]);
const split = (ra: number, rb: number, ct: number, rt: number, ctr: number) =>
  circuit(
    [supply, chip("t"), R("ra", ra), R("rb", rb), C("ct", ct), R("rt", rt), C("ctr", ctr)],
    [...power, W("v.pos", "ra.a"), W("t.7", "ra.b", "rb.a"), W("t.6", "rb.b", "ct.a"), W("v.neg", "ct.b", "ctr.b"), W("t.3", "rt.a"), W("rt.b", "t.2", "ctr.a")],
  );

/** `c`'s first `count` flips are the model's, however the run is split. */
function matches(c: Circuit, thr: Pin, trig: Pin, count: number) {
  const next = model(thr, trig, count + 2);
  expect(next.length).toBe(count + 2);
  const tEnd = (next[count - 1]! + next[count]!) / 2;
  let first: number[] | null = null;
  for (const frames of [1, 7, 331]) {
    // A late flip may fall either side of the end, the first `count` not.
    const got = flips(c, tEnd, frames);
    expect(Math.abs(got.length - count)).toBeLessThanOrEqual(1);
    // Interval by interval: a crossing lands 1 nV past its reference, which
    // a ramp of a few V/s takes up to a nanosecond over at every flip.
    got.slice(0, count).forEach((t, i) => {
      const [d, want] = i ? [t - got[i - 1]!, next[i]! - next[i - 1]!] : [t, next[0]!];
      expect(Math.abs(d - want), `flip ${i}`).toBeLessThan(1e-9 + 1e-8 * want);
    });
    first ??= got;
    expect(got).toEqual(first);
  }
}

/** Mulberry32. */
const random = (seed: number) => () => {
  seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};

describe("the NE555's switching delay", () => {
  it("stretches a clock by what each capacitor overshoots in it", () => {
    for (const [r, c] of [[10_000, 1e-6], [1000, 1e-8], [1000, 1e-9]] as const) matches(oneResistor(r, c), fromOut(r, c), fromOut(r, c), 40);
    for (const [ra, rb, c] of [[1000, 10_000, 1e-7], [1000, 1000, 1e-9]] as const) matches(astable(ra, rb, c), timing(ra, rb, c), timing(ra, rb, c), 40);
  });

  // TRIG comes back over a third while THR is still over two: OUT goes LOW,
  // takes TRIG down again, goes HIGH, and so on until DIS has emptied THR's
  // capacitor. With no delay that was one instant without end (-7).
  for (const [name, v] of Object.entries({
    "microseconds": [4210, 1370, 4.52e-9, 16.3e3, 9.27e-9],
    "TRIG far slower": [8170, 2160, 1.17e-9, 2090, 3.94e-7],
    "visible": [10_000, 10_000, 1e-5, 100_000, 1e-5],
  } as Record<string, [number, number, number, number, number]>)) {
    it(`chatters at its own speed where TRIG is slower than THR (${name})`, () => {
      matches(split(...v), timing(v[0], v[1], v[2]), fromOut(v[3], v[4]), name === "visible" ? 2000 : 60);
    });
  }

  it("oscillates with OUT wired straight to TRIG and THR, one delay each way", () => {
    // Let out of reset at 1 us: with RST high from the start the loop has no
    // resting state to load in, as a ring of inverters has none.
    const c = circuit(
      [supply, chip("t"), R("r", 1000), P("g", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 5, td: 1e-6, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 })],
      [W("v.pos", "t.8"), W("v.neg", "t.1", "g.neg"), W("g.pos", "t.4"), W("t.3", "r.a"), W("r.b", "t.2", "t.6")],
    );
    // OUT LOW leaves the pins under 0.02 of the supply: the curve's flat end.
    const got = flips(c, 1e-6 + 10.05 * (setS() + T_RESET));
    expect(got.length).toBe(21);
    for (let i = 2; i < got.length; i++) expect(got[i]! - got[i - 2]!).toBeCloseTo(setS() + T_RESET, 14);
  });

  // THR over CTL as CTL carries half of itself past a still TRIG: a set and a
  // reset answer at once, and took each other in turn until the solve gave up.
  it.each([
    ["two chips share TRIG and the signal on CTL", 2, 5e3],
    ["TRIG crosses at megahertz", 1, 3e6],
  ])("sets once a period while %s", (_, chips, f) => {
    const [stretch, TRIG] = [5000 / f, 1.2];
    const both = (...pins: string[]) => (chips === 2 ? pins : []);
    const c = circuit(
      [
        P("v", "voltage_source", ["pos", "neg"], { voltage: VS }),
        P("vq", "voltage_source", ["pos", "neg"], { voltage: TRIG }),
        P("g", "signal_gen", ["pos", "neg"], { waveform: "sine", phaseDeg: 0, offset: 2.5, amplitude: 1.5, frequency: f, rSource: 0 }),
        chip("t"), ...(chips === 2 ? [chip("u")] : []),
        R("ra", 1000), R("rb", 22_000), C("ct", 3.3e-9 * stretch), R("rq", 27_000), C("cq", 6.8e-9 * stretch),
      ],
      [
        W("v.pos", "t.8", "t.4", "ra.a", ...both("u.8", "u.4")),
        W("v.neg", "t.1", "g.neg", "ct.b", "vq.neg", "cq.b", ...both("u.1", "u.6")),
        W("t.7", "ra.b", "rb.a"), W("t.6", "rb.b", "ct.a"), W("vq.pos", "rq.a"),
        W("t.2", "rq.b", "cq.a", ...both("u.2")), W("t.5", "g.pos", ...both("u.5")),
      ],
    );
    // Half of CTL passes TRIG on its way up once a period, and nothing else sets the chip.
    const PERIODS = 20;
    const phase = Math.asin((2 * TRIG - 2.5) / 1.5) / (2 * Math.PI);
    const e = new CoreEngine();
    e.load(c);
    e.enableTrace(true);
    for (let k = 1; k <= 7; k++) e.advance((k * PERIODS) / f / 7);
    expect(e.lastAdvanceFailure ?? null).toBeNull();
    const sets = e.readTrace().filter((x) => x.key === "t" && x.value === 1).map((x) => x.t * f);
    e.dispose();
    // From the tenth period on TRIG's own capacitor has settled.
    const late = sets.filter((t) => t > 10.5);
    expect(late.length).toBe(PERIODS - 10);
    late.forEach((t, k) => expect(Math.abs(t - (11 + k + phase))).toBeLessThan(2e-4));
  });

  /** When OUT follows a set, seconds after it: `level(t)` of VCC is where TRIG stands, on the datasheet's curve alone. */
  const byTheCurve = (level: (t: number) => number) => {
    const [h, deepest] = [1e-10, { is: 0 }];
    let done = 0;
    for (let t = 0; ; t += h) {
      deepest.is = Math.max(deepest.is, 1 / 3 - level(t + h / 2));
      done += h / figure8S(1 / 3 - deepest.is);
      if (done >= 1) return t + h;
    }
  };
  /** The flip-flop's set and OUT's rise after it. OUT comes LOW through RST, let go at 4 us; THR is at ground. */
  const setAndRise = (parts: Part[], wires: ReturnType<typeof W>[], options?: { forceStepped: boolean }) => {
    const c = circuit(
      [chip("t"), P("rst", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 4, td: 4e-6, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), R("rl", 10_000), ...parts],
      [W("rst.pos", "t.4"), W("t.3", "rl.a"), W("t.1", "t.6", "rst.neg", "rl.b"), ...wires],
    );
    const at = (to: number, read: (e: CoreEngine) => void) => {
      const e = new CoreEngine();
      e.load(c, undefined, options);
      e.enableTrace(true);
      e.advance(to);
      expect(e.lastAdvanceFailure ?? null).toBeNull();
      read(e);
      e.dispose();
    };
    let set = 0;
    at(2e-5, (e) => (set = e.readTrace().filter((x) => x.key === "t" && x.value === 1).at(-1)!.t));
    let [low, high] = [set, set + 3e-6];
    while (high - low > 1e-10) {
      const mid = (low + high) / 2;
      at(mid, (e) => (e.getNetV()[e.getNetIdForPin("t", "3")!]! > 2 ? (high = mid) : (low = mid)));
    }
    return { set, rise: high - set };
  };

  // TRIG falls through an RC behind a ramp that ends, at `v2`, while the output is still on its way.
  it.each([
    [1.2, 1e-11, false, 3e-9], [1.5, 1e-11, false, 3e-9], [1.6, 1e-10, false, 3e-9], [1.6, 1e-9, false, 3e-9],
    [1.2, 1e-11, true, 8e-9], [1.5, 1e-11, true, 8e-9], [1.6, 1e-10, true, 8e-9],
  ])("keeps the datasheet's time where TRIG falls to %d V behind %d F and stops (stepped: %s)", (v2, cap, forceStepped, within) => {
    const [t0, dur, tau] = [5e-6, 1e-6, 1000 * cap];
    const { set, rise } = setAndRise(
      [P("v", "voltage_source", ["pos", "neg"], { voltage: 5 }), P("g", "pulse_gen", ["pos", "neg"], { v1: 5, v2, td: t0, tr: dur, tf: 1e-9, pw: 1, per: 2 }), R("rq", 1000), C("cq", cap)],
      [W("v.pos", "t.8"), W("t.1", "v.neg", "g.neg", "cq.b"), W("g.pos", "rq.a"), W("rq.b", "t.2", "cq.a")],
      { forceStepped },
    );
    const slope = (v2 - 5) / dur;
    const ramped = (u: number) => 5 + slope * (u - tau * -Math.expm1(-u / tau));
    const trig = (t: number) => (t < t0 + dur ? ramped(t - t0) : v2 + (ramped(dur) - v2) * Math.exp(-(t - t0 - dur) / tau));
    expect(Math.abs(rise - byTheCurve((t) => trig(set + t) / 5))).toBeLessThan(within);
  });

  it.each([0, 1.2, 1.6])("times a set an edit makes, with TRIG taken to %d V by it", (volts) => {
    const board = (trig: number) =>
      circuit(
        [supply, chip("t"), P("vt", "voltage_source", ["pos", "neg"], { voltage: trig }), P("rst", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 4, td: 1e-6, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), R("rl", 10_000)],
        [W("v.pos", "t.8"), W("v.neg", "t.1", "t.6", "vt.neg", "rst.neg", "rl.b"), W("vt.pos", "t.2"), W("rst.pos", "t.4"), W("t.3", "rl.a")],
      );
    const out = [0, -2e-9, 2e-9].map((off, k) => {
      const e = new CoreEngine();
      e.load(board(4));
      e.advance(5e-6);
      e.load(board(volts));
      if (k > 0) e.advance(5e-6 + figure8S(volts / VS) + off);
      const v = e.getNetV()[e.getNetIdForPin("t", "3")!]!;
      e.dispose();
      return v > 2;
    });
    expect(out).toEqual([false, false, true]);
  });

  it.each([false, true])("goes by TRIG's own depth when RESET lets go of it under its reference (stepped: %s)", (forceStepped) => {
    // It charges from 0 V at 10 us, to 1.615 V by RESET's end in long frames: read as last published, it was still at 0.
    const [tau, let_go] = [1e-5, 3.9e-6 + 5e-10];
    const c = circuit(
      [supply, chip("t"), P("rst", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 1, td: 3.9e-6, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), R("rl", 10_000), R("rq", 1000), C("cq", tau / 1000)],
      [W("v.pos", "t.8", "rq.a"), W("v.neg", "t.1", "t.6", "rst.neg", "rl.b", "cq.b"), W("rst.pos", "t.4"), W("t.3", "rl.a"), W("rq.b", "cq.a", "t.2")],
    );
    const due = let_go + byTheCurve((t) => -Math.expm1(-(let_go + t) / tau));
    const out = [-3e-9, 3e-9].map((off) => {
      const e = new CoreEngine();
      e.load(c, undefined, { forceStepped });
      e.advance(due + off);
      const v = e.getNetV()[e.getNetIdForPin("t", "3")!]!;
      e.dispose();
      return v > 2;
    });
    expect(out).toEqual([false, true]);
  });

  // Stepped, most of what is left is the solver's own voltages: some 10 mV off in the first tens of ns after a step into the RC.
  it.each([[false, 4e-9], [true, 1.5e-8]])("follows TRIG, CTL and the supply wherever they go in the meantime, in any frames (stepped: %s)", (forceStepped, within) => {
    const r = random(5552014);
    const between = (a: number, b: number) => a + (b - a) * r();
    const [T0, H] = [1e-5, 2e-10];
    type Line = { v1: number; v2: number; td: number; tr: number };
    const at = (l: Line, t: number) => l.v1 + (l.v2 - l.v1) * Math.min(1, Math.max(0, (t - l.td) / l.tr));
    const gen = (id: string, l: Line) => P(id, "pulse_gen", ["pos", "neg"], { ...l, tf: 1e-9, pw: 1, per: 2 });
    for (let n = 0; n < 40; n++) {
      const later = (v1: number, v2: number): Line => ({ v1, v2, td: T0 + between(3e-8, 9e-7), tr: r() < 0.4 ? 1e-9 : between(2e-8, 8e-7) });
      // TRIG falls to a level near its reference and moves on from there, up or down, itself or behind an RC.
      const [level, tau] = [between(1.2, 1.62), 10 ** between(-8.5, -6.7)];
      const [a, b] = [{ v1: 5, v2: level, td: T0, tr: 1e-9 }, later(0, between(0.3, 1.6) - level)];
      const [rc, ctl, vcc] = [r() < 0.4, r() < 0.4 ? later(10 / 3, between(3.4, 4.5)) : null, later(5, r() < 0.4 ? between(5.2, 9) : 5)];
      const parts = [gen("a", a), gen("b", b), gen("q", vcc), P("v5", "voltage_source", ["pos", "neg"], { voltage: 5 }), chip("x")];
      const wires = [W("a.neg", "b.pos"), W("b.neg", "t.1", "q.neg", "v5.neg", "x.1", "x.2", "x.6"), W("q.pos", "t.8"), W("v5.pos", "x.8"), W("t.3", "x.4")];
      if (rc) {
        parts.push(R("rq", 1000), C("cq", tau / 1000));
        wires.push(W("a.pos", "rq.a"), W("rq.b", "cq.a", "t.2"), W("t.1", "cq.b"));
      } else wires.push(W("a.pos", "t.2"));
      if (ctl) {
        parts.push(gen("k", ctl));
        wires.push(W("k.pos", "t.5"), W("k.neg", "t.1"));
      }
      const c = circuit(
        [chip("t"), P("rst", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 4, td: 1e-6, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), R("rl", 10_000), ...parts],
        [W("rst.pos", "t.4"), W("t.3", "rl.a"), W("t.1", "t.6", "rst.neg", "rl.b"), ...wires],
      );
      // The second chip stands reset until the first one's OUT lets go of its RESET.
      for (const frames of [1, 37]) {
        const e = new CoreEngine();
        e.load(c, undefined, { forceStepped });
        e.enableTrace(true);
        for (let k = 1; k <= frames; k++) e.advance((k * 1.6e-5) / frames);
        expect(e.lastAdvanceFailure ?? null).toBeNull();
        const set = e.readTrace().find((y) => y.key === "t" && y.value === 1 && y.t > 2e-6)!.t;
        const rise = e.readTrace().find((y) => y.key === "x" && y.value === 1 && y.t > set)!.t - set;
        e.dispose();
        let trig = 5;
        const source = (t: number) => at(a, t) + at(b, t);
        if (rc) for (let t = T0; t < set; t += H) trig += (source(t + H / 2) - trig) * -Math.expm1(-Math.min(H, set - t) / tau);
        const want = byTheCurve((t) => {
          if (rc) trig += (source(set + t) - trig) * -Math.expm1(-1e-10 / tau);
          else trig = source(set + t);
          return 1 / 3 - ((ctl ? at(ctl, set + t) / 2 : at(vcc, set + t) / 3) - trig) / at(vcc, set + t);
        });
        expect(Math.abs(rise - want), `board ${n}, ${frames} frames: ${rise} s, not ${want}`).toBeLessThan(within);
      }
    }
  });

  it("follows a supply that rises while the output is on its way", () => {
    // TRIG stands at 1.6 V. VCC goes from 4.5 V, a third of which is under it, to 9 V in 1 us.
    const { set, rise } = setAndRise(
      [P("vs", "pulse_gen", ["pos", "neg"], { v1: 4.5, v2: 9, td: 1e-5, tr: 1e-6, tf: 1e-9, pw: 1, per: 2 }), P("vt", "voltage_source", ["pos", "neg"], { voltage: 1.6 })],
      [W("vs.pos", "t.8"), W("t.1", "vs.neg", "vt.neg"), W("vt.pos", "t.2")],
    );
    expect(Math.abs(rise - byTheCurve((t) => 1.6 / (4.5 + 4.5 * Math.min(1, (set + t - 1e-5) / 1e-6))))).toBeLessThan(3e-9);
  });

  it.each([[3e-8, 0.5], [1e-7, 0.5], [1e-7, 1.4], [3e-7, 1.4]])("is not hurried by a supply that is stepped on its own (TRIG by %d s to %d V)", (tau, v2) => {
    // Pin 8 behind 10 ohm on its own capacitor, CTL on a source: TRIG's partition and the supply's each take their own steps.
    const { set, rise } = setAndRise(
      [P("v", "voltage_source", ["pos", "neg"], { voltage: 5 }), R("rs", 10), C("cs", 1e-7), P("k", "voltage_source", ["pos", "neg"], { voltage: 10 / 3 }), P("g", "pulse_gen", ["pos", "neg"], { v1: 5, v2, td: 1e-5, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), R("rq", 1000), C("cq", tau / 1000)],
      [W("v.pos", "rs.a"), W("rs.b", "t.8", "cs.a"), W("k.pos", "t.5"), W("t.1", "v.neg", "cs.b", "k.neg", "g.neg", "cq.b"), W("g.pos", "rq.a"), W("rq.b", "t.2", "cq.a")],
    );
    // What the chip draws through the 10 ohm leaves pin 8 some 50 mV down: 1 % of the depth's share.
    const e = new CoreEngine();
    e.load(circuit([supply, chip("t"), R("rs", 10), P("k", "voltage_source", ["pos", "neg"], { voltage: 10 / 3 }), R("rl", 10_000)], [W("v.pos", "rs.a", "t.2"), W("rs.b", "t.8", "t.6"), W("k.pos", "t.5"), W("v.neg", "t.1", "t.4", "k.neg", "rl.b"), W("t.3", "rl.a")]));
    e.advance(1e-3);
    const vcc = e.getNetV()[e.getNetIdForPin("t", "8")!]!;
    e.dispose();
    const from = 1e-5 + 5e-10;
    const want = byTheCurve((t) => 1 / 3 - (5 / 3 - (v2 + (5 - v2) * Math.exp(-(set + t - from) / tau))) / vcc);
    expect(Math.abs(rise - want), `${rise} s, not ${want}`).toBeLessThan(6e-9);
  });

  it("runs on where a generator on CTL takes the reference back over TRIG during the set", () => {
    // Pin 8 behind a resistor, TRIG on an RC and CTL on a triangle: the crossings close while the set is under way.
    const seen = [10, 1000].flatMap((rs) =>
      [5e5, 5.6e5, 6.2e5, 6.8e5, 7.4e5, 8e5, 8.6e5, 9.2e5, 9.8e5].map((frequency) => {
        const pulse = (id: string, v1: number, v2: number, td: number) => P(id, "pulse_gen", ["pos", "neg"], { v1, v2, td, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 });
        const c = circuit(
          [supply, chip("t"), R("rs", rs), pulse("rst", 0, 4, 1e-6), R("rl", 10_000), pulse("a", 5, 1.5, 4e-6), R("rq", 1000), C("cq", 3e-11), P("k", "signal_gen", ["pos", "neg"], { waveform: "triangle", offset: 3.3, amplitude: 0.8, frequency, phaseDeg: 0, rSource: 0 })],
          [W("v.neg", "t.1", "t.6", "rst.neg", "rl.b", "a.neg", "cq.b", "k.neg"), W("v.pos", "rs.a"), W("rs.b", "t.8"), W("rst.pos", "t.4"), W("t.3", "rl.a"), W("a.pos", "rq.a"), W("rq.b", "cq.a", "t.2"), W("k.pos", "t.5")],
        );
        const e = new CoreEngine();
        e.load(c);
        e.enableTrace(true);
        e.advance(8e-6);
        const failure = e.lastAdvanceFailure?.message ?? null;
        const out = e.readTrace().some((x) => x.key === "t" && x.value === 1 && x.t > 4e-6);
        e.dispose();
        return { rs, frequency, failure, out };
      }),
    );
    expect(seen.filter((x) => x.failure !== null || !x.out)).toEqual([]);
  });

  it("goes on with a stepped set across an edit made just before its end", () => {
    const parts = [supply, chip("t"), P("g", "pulse_gen", ["pos", "neg"], { v1: 5, v2: 1.2, td: 1e-5, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), R("rq", 1000), C("cq", 1e-10), P("rst", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 4, td: 1e-6, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), R("rl", 10_000)];
    const wires = [W("v.pos", "t.8"), W("v.neg", "t.1", "t.6", "g.neg", "cq.b", "rst.neg", "rl.b"), W("g.pos", "rq.a"), W("rq.b", "cq.a", "t.2"), W("rst.pos", "t.4"), W("t.3", "rl.a")];
    const { set, rise } = setAndRise(parts.filter((p) => !["t", "rst", "rl"].includes(p.id)), [W("v.pos", "t.8"), W("t.1", "v.neg", "g.neg", "cq.b"), W("g.pos", "rq.a"), W("rq.b", "cq.a", "t.2")], { forceStepped: true });
    for (const before of [1.5e-9, 1e-9, 4e-10]) {
      const e = new CoreEngine();
      e.load(circuit(parts, wires), undefined, { forceStepped: true });
      e.advance(set + rise - before);
      e.load(circuit([...parts, R("other", 1000)], [...wires, W("v.pos", "other.a"), W("v.neg", "other.b")]), undefined, { forceStepped: true });
      e.advance(set + rise + 3e-10);
      expect(e.getNetV()[e.getNetIdForPin("t", "3")!]!).toBeGreaterThan(4.5);
      e.dispose();
    }
  });

  it("starts a set again when its supply comes back", () => {
    // TRIG goes to ground at 10 us; the supply is away from 50 ns into the set for 1 us.
    const back = 1e-5 + 5e-8 + 1e-6 + 2e-9;
    const c = circuit(
      [chip("t"), P("vs", "pulse_gen", ["pos", "neg"], { v1: 5, v2: 0, td: 1e-5 + 5e-8, tr: 1e-9, tf: 1e-9, pw: 1e-6, per: 2 }), P("g", "pulse_gen", ["pos", "neg"], { v1: 5, v2: 0, td: 1e-5, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), P("rst", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 5, td: 1e-6, tr: 1e-9, tf: 1e-9, pw: 1, per: 2 }), R("rl", 10_000)],
      [W("vs.pos", "t.8"), W("t.1", "t.6", "vs.neg", "g.neg", "rst.neg", "rl.b"), W("g.pos", "t.2"), W("rst.pos", "t.4"), W("t.3", "rl.a")],
    );
    const out = [1e-7, 1.3e-7].map((after) => {
      const e = new CoreEngine();
      e.load(c);
      e.advance(back + after);
      const v = e.getNetV()[e.getNetIdForPin("t", "3")!]!;
      e.dispose();
      return v;
    });
    expect(out[0]).toBeLessThan(0.5);
    expect(out[1]).toBeGreaterThan(4.5);
  });

  it.each([false, true])("goes on with a set across an edit made during it (stepped: %s)", (forceStepped) => {
    const board = astable(1000, 1000, 1e-7);
    const edited = circuit([...(board.components as unknown as Part[]), R("other", 1000)], [board.wires as unknown as ReturnType<typeof W>, W("v.pos", "other.a"), W("v.neg", "other.b")]);
    const trace = (e: CoreEngine) => e.readTrace().filter((x) => x.key === "t" && x.t > 0).map((x) => x.t);
    const run = (cut?: number) => {
      const e = new CoreEngine();
      e.load(board, undefined, { forceStepped });
      e.enableTrace(true);
      let before: number[] = [];
      if (cut !== undefined) {
        e.advance(cut);
        before = trace(e);
        e.load(edited, undefined, { forceStepped });
        e.enableTrace(true);
      }
      e.advance(6e-4);
      expect(e.lastAdvanceFailure ?? null).toBeNull();
      const all = [...before, ...trace(e).filter((t) => cut === undefined || t > cut)];
      e.dispose();
      return all;
    };
    const whole = run();
    // The first set: HIGH, LOW, then this one, about 1.2 us before OUT.
    for (const into of [1e-9, 3e-7, 9e-7]) {
      const parts = run(whole[1]! + into);
      expect(parts.length).toBe(whole.length);
      expect(Math.max(...parts.map((t, k) => Math.abs(t - whole[k]!)))).toBeLessThan(forceStepped ? 1e-8 : 1e-10);
    }
  });

  it("switches a second chip on the same capacitor with the first, whatever is on one's CTL", () => {
    // Its reference is the first's to a few nV. The capacitor used to be turned round before it got there.
    for (const [parts, wires] of [[[R("rx", 1000)], [W("t.5", "rx.a")]], [[R("rx", 1000)], [W("x.5", "rx.a")]], [[C("cx", 1e-9)], [W("t.5", "cx.a"), W("v.neg", "cx.b")]]] as [Part[], ReturnType<typeof W>[]][]) {
      const c = circuit([supply, chip("t"), chip("x"), R("ra", 1000), R("rb", 1000), C("ct", 1e-7), ...parts], [W("v.pos", "t.8", "t.4", "x.8", "x.4", "ra.a"), W("v.neg", "t.1", "x.1", "ct.b"), W("t.7", "ra.b", "rb.a"), W("rb.b", "ct.a", "t.2", "t.6", "x.2", "x.6"), ...wires]);
      const e = new CoreEngine();
      e.load(c);
      e.enableTrace(true);
      e.advance(5e-3);
      const [t, x] = ["t", "x"].map((key) => e.readTrace().filter((y) => y.key === key && y.t > 2e-4).map((y) => y.t));
      e.dispose();
      expect(t!.length).toBeGreaterThan(40);
      expect(x!.length).toBe(t!.length);
      x!.forEach((at, k) => expect(Math.abs(at - t![k]!)).toBeLessThan(1e-9));
    }
  });

  it("moves OUT and DIS together, the delay after the comparator", () => {
    // 10 nF charged through 10 k: THR reaches 2/3 at RC ln 3.
    const c = circuit([supply, chip("t"), R("r", 10_000), C("c", 1e-8), R("p", 1000)], [...power, W("v.pos", "r.a", "p.a"), W("r.b", "t.6", "c.a"), W("t.2", "v.pos"), W("p.b", "t.7"), W("v.neg", "c.b")]);
    const at = 1e-4 * Math.log(3);
    const read = (t: number) => {
      const e = new CoreEngine();
      e.load(c);
      e.advance(t);
      const v = e.getNetV();
      const pin = (p: string) => v[e.getNetIdForPin("t", p)!]!;
      const out = [pin("3"), pin("7")];
      e.dispose();
      return out;
    };
    const [before, after] = [read(at + T_RESET - 1e-9), read(at + T_RESET + 1e-9)];
    expect(before[0]).toBeGreaterThan(4.8);
    expect(before[1]).toBeGreaterThan(4.9);
    expect(after[0]).toBeLessThan(0.2);
    expect(after[1]).toBeLessThan(0.1);
  });

  it("tries a chip held off on a current-limited supply again as its capacitor passes TRIG's reference", () => {
    // Powered, the chip and the empty capacitor take 5.38 mA at the 4.05 V it
    // works from, more than its supply gives, so it is held off, and the capacitor goes on charging through both resistors.
    // It is tried again once in each advance, at the first event it is read
    // at: in one long one, where the capacitor passes TRIG's reference, at
    // RC ln 1.5, though that switches nothing. THR resets it at RC ln 3.
    const c = circuit([P("v", "bench_psu", ["pos", "neg"], { voltage: 5, iLimit: 5.36e-3 }), chip("t"), R("ra", 250), R("rb", 750), C("c", 1e-6)], [W("v.pos", "t.8", "t.4", "ra.a"), W("v.neg", "t.1", "c.b"), W("t.7", "ra.b", "rb.a"), W("rb.b", "t.2", "t.6", "c.a")]);
    const [first, second] = flips(c, 1e-2);
    expect(first! / (1000e-6 * Math.log(1.5))).toBeCloseTo(1, 7);
    expect(second! / (1000e-6 * Math.log(3))).toBeCloseTo(1, 7);
  });
});

describe("random boards of two to four 555s on one timing capacitor", () => {
  it("all switch together, at the period the resistors, the capacitor and the delays give, and none is lost", () => {
    const r = random(20261231);
    const log = (a: number, b: number) => a * (b / a) ** r();
    const pick = <X>(...of: X[]) => of[Math.floor(r() * of.length)]!;
    for (let n = 0; n < 40; n++) {
      // A third of them with a time constant near the delays themselves.
      const [vs, ra, rb, ct] = [pick(5, 9, 12, 15), log(700, 5e4), log(200, n % 3 ? 5e4 : 2e3), log(1e-10, n % 3 ? 1e-7 : 1e-9)];
      const ids = ["t", "x", "y", "z"].slice(0, pick(2, 3, 4));
      const parts = [P("v", "voltage_source", ["pos", "neg"], { voltage: vs }), R("ra", ra), R("rb", rb), C("ct", ct)];
      const wires = [W("v.neg", "ct.b"), W("v.pos", "ra.a"), W("t.7", "ra.b", "rb.a"), W("rb.b", "ct.a")];
      let settled = 0;
      const on: string[] = [];
      for (const id of ids) {
        parts.push(chip(id));
        wires.push(W("v.pos", `${id}.8`, `${id}.4`), W("v.neg", `${id}.1`), W("ct.a", `${id}.2`, `${id}.6`));
        const ctl = pick("open", "capacitor", "loose resistor");
        on.push(ctl);
        if (ctl === "capacitor") {
          const c = log(1e-9, 1e-8);
          settled = Math.max(settled, 25 * 3334 * c);
          parts.push(C(`cc${id}`, c));
          wires.push(W(`${id}.5`, `cc${id}.a`), W("v.neg", `cc${id}.b`));
        } else if (ctl === "loose resistor") {
          parts.push(R(`r${id}`, 1000));
          wires.push(W(`${id}.5`, `r${id}.a`));
        }
      }
      // Every reference is a third and two thirds of the supply once CTL's capacitor has charged.
      const pin = timing(ra, rb, ct);
      const [foot, tauH, tauL] = [10 / (10 + ra), pin.high[1], pin.low[1]];
      const d = setS({ from: 1 / 3, to: foot, tauS: tauL, vs: 1 });
      const bottom = foot + (1 / 3 - foot) * Math.exp(-d / tauL);
      const top = 1 - (1 / 3) * Math.exp(-T_RESET / tauH);
      const period = d + tauH * Math.log(3 * (1 - bottom)) + T_RESET + tauL * Math.log((top - foot) / (1 / 3 - foot));
      const board = `board ${n}: ${vs} V, ${ra.toPrecision(4)}, ${rb.toPrecision(4)}, ${ct.toPrecision(3)} F, CTL ${on.join(", ")}`;

      const e = new CoreEngine();
      e.load(circuit(parts, wires));
      e.enableTrace(true);
      e.advance(settled + 12 * period);
      expect(e.lastAdvanceFailure ?? null, board).toBeNull();
      const [first, ...others] = ids.map((id) => e.readTrace().filter((y) => y.key === id && y.t > settled + period).map((y) => y.t));
      e.dispose();
      expect(first!.length, board).toBeGreaterThan(19);
      expect(Math.abs((first![18]! - first![0]!) / (9 * period) - 1), board).toBeLessThan(1e-6);
      for (const other of others) {
        expect(other.length, board).toBe(first!.length);
        expect(Math.max(...other.map((t, k) => Math.abs(t - first![k]!))), board).toBeLessThan(2e-8);
      }
    }
  });
});
