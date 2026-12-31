import { beforeAll, describe, expect, it } from "vitest";
import type { Circuit } from "../../src/circuit/types.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { NE555_DELAYS } from "./equivalence/ne555-delays.js";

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
/** Off OUT through `r`: 4.9 V or 0.1 V behind 20 ohm. */
const fromOut = (r: number, c: number): Pin => ({ high: behind(VS - 0.1, r + 20, c), low: behind(0.1, r + 20, c) });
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
    // OUT LOW leaves the pins at 0.1 V, 0.02 of the supply: the curve's flat end.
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
    // Powered, the chip pulls its 8 mA supply down through RA and DIS and is
    // held off, and the capacitor goes on charging through both resistors.
    // It is tried again once in each advance, at the first event it is read
    // at: in one long one, where the capacitor passes TRIG's reference, at
    // RC ln 1.5, though that switches nothing. THR resets it at RC ln 3.
    const c = circuit([P("v", "bench_psu", ["pos", "neg"], { voltage: 5, iLimit: 8e-3 }), chip("t"), R("ra", 330), R("rb", 1000), C("c", 1e-6)], [W("v.pos", "t.8", "t.4", "ra.a"), W("v.neg", "t.1", "c.b"), W("t.7", "ra.b", "rb.a"), W("rb.b", "t.2", "t.6", "c.a")]);
    const [first, second] = flips(c, 1e-2);
    expect(first! / (1330e-6 * Math.log(1.5))).toBeCloseTo(1, 7);
    expect(second! / (1330e-6 * Math.log(3))).toBeCloseTo(1, 7);
  });
});
