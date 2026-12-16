/**
 * W3-H H1: hub rails in separate sections run on the core (they declined -3,
 * "more than one hub rail", before): two batteries, and two current-limited
 * bench supplies through their CC exits, at every host step of six cadences.
 * Neither board has a ground part, so both sections are anchored (the
 * compiler's section anchors). Two references, both kept at the merge of
 * wip/ramp2 into wip/psunl (PSUNL5): classic at a fine step (W3-H4) and a
 * closed form (RAMP18).
 *
 * W3-H4, R174: the reference is classic at a fine step, not classic at the
 * cadence. Classic integrates each RC by backward Euler at the host step, an
 * O(h) error that the core's closed form does not have. Against the analytic
 * RC solution (ship-logs/w3h4/probe.mts, probe-psu.mts) classic is 40.1 W0
 * off on the batteries' n1 at 1 ms and still 0.30 W0 at 7 us (1.04 mV, over
 * this test's 100 uV bound); on the supplies it is 193 W0 off on br's current
 * at 1 ms and 1.31 W0 at 7 us. The core is within 0.0011 W0 of it at every
 * cadence. This test never passed: 12/12 failed at 51e1ba2 (H1 itself) with
 * the same numbers as at f404b44 and b9adef5.
 *
 * Ruling R174 (classic is the less accurate engine here): the core is judged
 * within W0 against an independent closed-form reference at every sample, and
 * classic's distance from that reference is recorded as a divergence row, not
 * asserted. Classic integrates these RC sections by backward Euler, first order
 * in h (RAMP18): batteries 0.141 V off the closed form at 1 ms, 1.47e-2 V at
 * 0.1 ms, 1.48e-3 V at 10 us; bench supplies 7.3e-2 V at 1 ms down to 5.2e-4 V at
 * 7 us, hundreds to thousands of samples past W0. The core is within 1.1e-6 V and
 * 7.3e-9 A of it at every sample of every cadence (0.0002 W0).
 */
import { afterAll, beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];

const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Comp =>
  ({ id, kind, pins: pins.map((p) => ({ id: p })), params }) as Comp;

/** W0: voltages 100 uV + 1e-3 relative; currents 1 nA + 1e-3 relative. */
const w0v = (x: number): number => 1e-4 + 1e-3 * Math.abs(x);
const w0i = (x: number): number => 1e-9 + 1e-3 * Math.abs(x);

/** One section: `src` into a series RC and a resistive load. */
const section = (tag: string, src: Comp, r: number, c: number, load: number) => ({
  components: [src, part(`${tag}r`, "resistor", ["a", "b"], { resistance: r }), part(`${tag}c`, "capacitor", ["a", "b"], { capacitance: c }), part(`${tag}l`, "resistor", ["a", "b"], { resistance: load })],
  wires: [
    wire(src.id, "pos", `${tag}r`, "a"),
    wire(`${tag}r`, "b", `${tag}c`, "a"),
    wire(`${tag}c`, "b", src.id, "neg"),
    wire(src.id, "pos", `${tag}l`, "a"),
    wire(`${tag}l`, "b", src.id, "neg"),
  ],
});

const join = (...parts: { components: Comp[]; wires: SimCircuit["wires"] }[]): SimCircuit =>
  ({ components: parts.flatMap((p) => p.components), wires: parts.flatMap((p) => p.wires) }) as SimCircuit;

const BOARDS: { name: string; circuit: SimCircuit; t: number }[] = [
  {
    name: "two batteries",
    circuit: join(
      section("a", part("bat1", "battery_pack", ["pos", "neg"], { voltage: 9, internalResistance: 0.5 }), 1000, 10e-6, 330),
      section("b", part("bat2", "battery_pack", ["pos", "neg"], { voltage: 5, internalResistance: 0.2 }), 470, 22e-6, 100),
    ),
    t: 6e-3,
  },
  {
    name: "two limited bench supplies",
    circuit: join(
      section("a", part("psu1", "bench_psu", ["pos", "neg"], { voltage: 5, iLimit: 0.01 }), 100, 100e-6, 2000),
      section("b", part("psu2", "bench_psu", ["pos", "neg"], { voltage: 12, iLimit: 0.02 }), 220, 47e-6, 5000),
    ),
    t: 60e-3,
  },
];

const CADENCES = [1e-3, 2.5e-4, 1e-4, 3e-5, 1e-5, 7e-6];

/** The reference grid: every cadence is a whole number of FINE steps. */
const FINE = 1e-6;

type Run = { v: Map<string, Float64Array>; i: Map<string, Float64Array> };

/** Classic at step `h` for `t`, sampled every `every` steps. */
function classicRun(circuit: SimCircuit, h: number, t: number, every: number): Run {
  const sim = new SimEngine();
  sim.load(circuit);
  const n = Math.round(t / (h * every));
  const run: Run = { v: new Map(), i: new Map() };
  const put = (m: Map<string, Float64Array>, rec: Record<string, number>, k: number) => {
    for (const [id, x] of Object.entries(rec)) {
      let col = m.get(id);
      if (col === undefined) m.set(id, (col = new Float64Array(n + 1).fill(Number.NaN)));
      col[k] = x;
    }
  };
  for (let k = 1; k <= n; k++) {
    for (let j = 0; j < every; j++) sim.step(h);
    put(run.v, sim.getNetV(), k);
    put(run.i, sim.getElementI(), k);
  }
  return run;
}

/** Richardson's `2 fine - coarse` at every sample of `coarse`; `fine`'s sample `ratio k` is the same instant. */
function extrapolate(fine: Run, coarse: Run, ratio: number): Run {
  const one = (f: Map<string, Float64Array>, c: Map<string, Float64Array>) =>
    new Map([...c].map(([id, col]) => [id, col.map((x, k) => 2 * (f.get(id)?.[ratio * k] ?? Number.NaN) - x)] as const));
  return { v: one(fine.v, coarse.v), i: one(fine.i, coarse.i) };
}

/**
 * R174's fine reference: classic at FINE and FINE / 2, extrapolated
 * (backward Euler's error is O(h), so `2 v(h/2) - v(h)` cancels it), at every
 * multiple of FINE. It refuses itself (throws) unless the extrapolation from
 * 2 FINE and FINE agrees with it within 0.1 W0 at every even sample.
 */
function fineReference(circuit: SimCircuit, t: number): Run {
  const [r2, r1, rh] = [classicRun(circuit, 2 * FINE, t, 1), classicRun(circuit, FINE, t, 1), classicRun(circuit, FINE / 2, t, 2)];
  const ref = extrapolate(rh, r1, 1);
  const check = extrapolate(r1, r2, 2);
  for (const [m, c, w0] of [[ref.v, check.v, w0v], [ref.i, check.i, w0i]] as const) {
    for (const [id, col] of c) {
      for (let k = 1; k < col.length; k++) {
        const want = m.get(id)?.[2 * k] ?? Number.NaN;
        if (!(Math.abs(col[k] - want) <= 0.1 * w0(want))) throw new Error(`fine reference refused: ${id} at ${2 * k} us`);
      }
    }
  }
  return ref;
}


/**
 * The reference, written out in closed form (neither engine): each section is source -> R -> C with the load RL across
 * the source. Battery: its emf, ideal (the 1 Ah cell's state-of-charge drain moves it under 6e-7 V over the run, under
 * 0.001 W0, left out). Bench supply: constant current at iLimit while the terminal is under Vset (vc -> I RL with
 * tau1 = C (R + RL)), then constant voltage (vc -> Vset with tau2 = R C) from the instant t1 the terminal reaches Vset.
 * Nets and element currents are keyed as both engines key them; each source's negative terminal is its section's anchor,
 * 0 V (`gnd` and `n4`).
 */
interface Sec { src: string; v: number; iLimit?: number; r: number; c: number; rl: number; p: string; m: string; neg: string; rn: string; cn: string; ln: string }
const SECTIONS: Record<string, Sec[]> = {
  "two batteries": [
    { src: "bat1", v: 9, r: 1000, c: 10e-6, rl: 330, p: "n0", m: "n1", neg: "gnd", rn: "ar", cn: "ac", ln: "al" },
    { src: "bat2", v: 5, r: 470, c: 22e-6, rl: 100, p: "n2", m: "n3", neg: "n4", rn: "br", cn: "bc", ln: "bl" },
  ],
  "two limited bench supplies": [
    { src: "psu1", v: 5, iLimit: 0.01, r: 100, c: 100e-6, rl: 2000, p: "n0", m: "n1", neg: "gnd", rn: "ar", cn: "ac", ln: "al" },
    { src: "psu2", v: 12, iLimit: 0.02, r: 220, c: 47e-6, rl: 5000, p: "n2", m: "n3", neg: "n4", rn: "br", cn: "bc", ln: "bl" },
  ],
};

function closedForm(s: Sec, t: number): { v: Record<string, number>; i: Record<string, number> } {
  let vp: number;
  let vc: number;
  if (s.iLimit === undefined) {
    vp = s.v;
    vc = s.v * (1 - Math.exp(-t / (s.r * s.c)));
  } else {
    const I = s.iLimit;
    const tau1 = s.c * (s.r + s.rl);
    const vcAtCv = (s.v * (s.r + s.rl) - I * s.r * s.rl) / s.rl;
    const t1 = -tau1 * Math.log(1 - vcAtCv / (I * s.rl));
    if (t <= t1) {
      vc = I * s.rl * (1 - Math.exp(-t / tau1));
      vp = (I * s.r * s.rl + vc * s.rl) / (s.r + s.rl);
    } else {
      vc = s.v - (s.v - vcAtCv) * Math.exp(-(t - t1) / (s.r * s.c));
      vp = s.v;
    }
  }
  const ir = (vp - vc) / s.r;
  const il = vp / s.rl;
  return { v: { [s.p]: vp, [s.m]: vc, [s.neg]: 0 }, i: { [s.rn]: ir, [s.cn]: ir, [s.ln]: il, [s.src]: -(ir + il) } };
}

/** Classic's distance from the reference, one row per board and cadence (R174's divergence record). */
const divergenceRows: string[] = [];

beforeAll(async () => {
  await initCore();
});

afterAll(() => {
  console.log(`W3-H H1, classic off the closed-form reference (R174, recorded, not asserted):\n${divergenceRows.join("\n")}`);
});

describe.each(BOARDS)("W3-H H1: $name in separate sections, fine classic reference", ({ circuit, t }) => {
  let ref: Run;
  beforeAll(() => {
    ref = fineReference(circuit, t);
  }, 120_000);

  it.each(CADENCES)("agrees with the fine reference within W0 at every host step of %s s", (h) => {
    const core = new CoreEngine();
    core.load(circuit);
    const steps = Math.round(t / h);
    const per = Math.round(h / FINE);
    let worst = 0;
    for (let k = 1; k <= steps; k++) {
      core.advance(k * h);
      const kv = core.getNetV();
      for (const [net, col] of ref.v) {
        const want = col[k * per] ?? Number.NaN;
        const got = kv[net] ?? Number.NaN;
        expect(Math.abs(got - want), `step ${k} net ${net}`).toBeLessThanOrEqual(w0v(want));
        worst = Math.max(worst, Math.abs(got - want));
      }
      const ki = core.getElementI();
      for (const [id, col] of ref.i) {
        const want = col[k * per] ?? Number.NaN;
        expect(Math.abs((ki[id] ?? Number.NaN) - want), `step ${k} element ${id}`).toBeLessThanOrEqual(w0i(want));
      }
    }
    expect(worst).toBeLessThan(1e-4);
    core.dispose();
  });

  it("classic at 1 ms is outside W0 of the fine reference (R174 divergence row)", () => {
    const coarse = classicRun(circuit, 1e-3, t, 1);
    const per = Math.round(1e-3 / FINE);
    let worst = 0;
    for (const [m, c, w0] of [[ref.v, coarse.v, w0v], [ref.i, coarse.i, w0i]] as const) {
      for (const [id, col] of c) {
        for (let k = 1; k < col.length; k++) {
          const want = m.get(id)?.[k * per] ?? Number.NaN;
          worst = Math.max(worst, Math.abs(col[k] - want) / w0(want));
        }
      }
    }
    expect(worst).toBeGreaterThan(1);
  });
});

describe.each(BOARDS)("W3-H H1: $name in separate sections, closed-form reference", ({ name, circuit, t }) => {
  it.each(CADENCES)("the core is within W0 of the closed-form reference at every host step of %s s", (h) => {
    const classic = new SimEngine();
    classic.load(circuit);
    const core = new CoreEngine();
    core.load(circuit);
    const steps = Math.round(t / h);
    const sections = SECTIONS[name]!;
    let worst = 0;
    const off = { v: 0, i: 0, samples: 0 };
    for (let k = 1; k <= steps; k++) {
      classic.step(h);
      core.advance(k * h);
      const [cv, kv, ci, ki] = [classic.getNetV(), core.getNetV(), classic.getElementI(), core.getElementI()];
      if (k === 1) {
        // The reference covers every net and element current either engine reports.
        const refs = sections.map((sec) => closedForm(sec, h));
        const nets = refs.flatMap((r) => Object.keys(r.v)).sort();
        const ids = refs.flatMap((r) => Object.keys(r.i)).sort();
        expect(Object.keys(kv).sort()).toEqual(nets);
        expect(Object.keys(cv).sort()).toEqual(nets);
        expect(Object.keys(ki).sort()).toEqual(ids);
        expect(Object.keys(ci).sort()).toEqual(ids);
      }
      for (const sec of sections) {
        const ref = closedForm(sec, k * h);
        for (const [net, want] of Object.entries(ref.v)) {
          const got = kv[net] ?? Number.NaN;
          expect(Math.abs(got - want), `step ${k} net ${net}: core ${got}, reference ${want}`).toBeLessThanOrEqual(w0v(want));
          worst = Math.max(worst, Math.abs(got - want));
          const d = Math.abs((cv[net] ?? Number.NaN) - want);
          off.v = Math.max(off.v, d);
          if (!(d <= w0v(want))) off.samples++;
        }
        for (const [id, want] of Object.entries(ref.i)) {
          const got = ki[id] ?? Number.NaN;
          expect(Math.abs(got - want), `step ${k} element ${id}: core ${got}, reference ${want}`).toBeLessThanOrEqual(w0i(want));
          const d = Math.abs((ci[id] ?? Number.NaN) - want);
          off.i = Math.max(off.i, d);
          if (!(d <= w0i(want))) off.samples++;
        }
      }
    }
    expect(worst).toBeLessThan(1e-4);
    divergenceRows.push(`${name} at ${h} s: classic worst ${off.v.toExponential(3)} V, ${off.i.toExponential(3)} A off the reference (${off.samples} samples past W0); core worst ${worst.toExponential(3)} V`);
    core.dispose();
  });
});
