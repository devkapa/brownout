/**
 * W3-T1: one six-cadence equivalence fixture per BJT kind. A transistor biased
 * through 100k from 2 V (NPN) or from 3 V below a 5 V emitter rail (PNP) sinks
 * or sources a 1k collector load whose 1 uF starts at 0 V; the collector
 * relaxes to the active point over a few milliseconds while the Early term
 * moves the collector current with it.
 *
 * R174: classic steps this circuit at the host's h with its own fixed step and is
 * off an independent fine reference by far more than W0 at every cadence coarser
 * than 10 us (0.50 V after the first 1 ms step), so the core is judged against the
 * reference: an RK4 integration of the classic semantics (w3-classic-semantics.md
 * 3.2: Ebers-Moll plus Early at 25 C, the 1e-12 S node shunt, no GMIN) with the
 * base solved by Newton at every evaluation, refused unless its runs at h and h/2
 * agree within 0.1 W0. Every host step of six cadences: the collector current and
 * the collector load's and base resistor's currents within W0, the collector
 * voltage they imply within W0. Classic's distance from the reference is the
 * recorded divergence row (printed, and asserted past W0 at 1 ms).
 */
import { beforeAll, describe, expect, it } from "vitest";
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

/** `vcc` 5 V, `vin` the bias, the transistor's catalog model (Is 1e-14, VA 75 / 100). */
function board(kind: "bjt_npn" | "bjt_pnp"): SimCircuit {
  const npn = kind === "bjt_npn";
  const components = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    part("vin", "voltage_source", ["pos", "neg"], { voltage: npn ? 2 : 3 }),
    part("rb", "resistor", ["a", "b"], { resistance: 100e3 }),
    part("rc", "resistor", ["a", "b"], { resistance: 1e3 }),
    part("cl", "capacitor", ["a", "b"], { capacitance: 1e-6 }),
    part("q1", kind, ["c", "b", "e"], { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: npn ? 75 : 100 }),
  ];
  const wires = npn
    ? [
        wire("vcc", "pos", "rc", "a"),
        wire("rc", "b", "q1", "c"),
        wire("q1", "c", "cl", "a"),
        wire("vin", "pos", "rb", "a"),
        wire("rb", "b", "q1", "b"),
        wire("q1", "e", "vcc", "neg"),
        wire("cl", "b", "vcc", "neg"),
        wire("vin", "neg", "vcc", "neg"),
      ]
    : [
        wire("vcc", "pos", "q1", "e"),
        wire("q1", "c", "rc", "a"),
        wire("q1", "c", "cl", "a"),
        wire("rc", "b", "vcc", "neg"),
        wire("cl", "b", "vcc", "neg"),
        wire("vin", "pos", "rb", "a"),
        wire("rb", "b", "q1", "b"),
        wire("vin", "neg", "vcc", "neg"),
      ];
  return { components, wires } as SimCircuit;
}

const CADENCES = [1e-3, 2.5e-4, 1e-4, 3e-5, 1e-5, 7e-6];
const T_END = 6e-3;

/** The fixture's law from the spec, polarity `pol`: `(ic, ib)` into the collector and base. */
function em(pol: number, va: number, vc: number, vb: number, ve: number): [number, number] {
  const vt = 8.617333262145e-5 * 298.15;
  const x = (v: number) => Math.exp(Math.min(v, 40 * vt) / vt) - 1;
  const iF = 1e-14 * x(pol * (vb - ve));
  const iR = 1e-14 * x(pol * (vb - vc));
  const early = Math.max(0, 1 + (pol * (vc - ve)) / va);
  return [pol * (iF * early - iR * 2), pol * (iF / 100 + iR)];
}

/** `(t, vc, vb)` on a uniform grid of `n` RK4 steps over `T_END`. */
function reference(kind: "bjt_npn" | "bjt_pnp", n: number): { vc: Float64Array; vb: Float64Array; h: number } {
  const npn = kind === "bjt_npn";
  const [pol, va, ve, vin] = npn ? [1, 75, 0, 2] : [-1, 100, 5, 3];
  const G = 1e-12;
  let vbGuess = npn ? 0.65 : 4.35;
  const base = (vc: number): number => {
    let vb = vbGuess;
    for (let i = 0; i < 100; i++) {
      const f = (v: number) => (vin - v) / 100e3 - em(pol, va, vc, v, ve)[1] - G * v;
      const d = (f(vb + 1e-7) - f(vb)) / 1e-7;
      const step = -f(vb) / d;
      vb += Math.max(-0.05, Math.min(0.05, step));
      if (Math.abs(step) < 1e-14) break;
    }
    vbGuess = vb;
    return vb;
  };
  const dv = (vc: number): number => {
    const ic = em(pol, va, vc, base(vc), ve)[0];
    const load = npn ? (5 - vc) / 1e3 : -vc / 1e3;
    return (load - ic - G * vc) / 1e-6;
  };
  const h = T_END / n;
  const vc = new Float64Array(n + 1);
  const vb = new Float64Array(n + 1);
  vb[0] = base(0);
  for (let k = 0; k < n; k++) {
    const v = vc[k]!;
    const k1 = dv(v);
    const k2 = dv(v + 0.5 * h * k1);
    const k3 = dv(v + 0.5 * h * k2);
    const k4 = dv(v + h * k3);
    vc[k + 1] = v + (h / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
    vb[k + 1] = base(vc[k + 1]!);
  }
  return { vc, vb, h };
}

function at(r: { vc: Float64Array; vb: Float64Array; h: number }, t: number): [number, number] {
  const n = r.vc.length - 1;
  const i = Math.min(n - 1, Math.floor(t / r.h));
  const f = (t - i * r.h) / r.h;
  return [r.vc[i]! + (r.vc[i + 1]! - r.vc[i]!) * f, r.vb[i]! + (r.vb[i + 1]! - r.vb[i]!) * f];
}

beforeAll(async () => {
  await initCore();
});

describe.each(["bjt_npn", "bjt_pnp"] as const)("W3-T1: %s collector RC against the fine reference (R174)", (kind) => {
  const npn = kind === "bjt_npn";
  const [pol, va, ve, vin] = npn ? [1, 75, 0, 2] : [-1, 100, 5, 3];
  const ref = reference(kind, 24_000);
  const half = reference(kind, 48_000);

  it("has a reference whose runs at h and h/2 agree within 0.1 W0", () => {
    for (let k = 0; k <= 24_000; k += 10) {
      const t = k * ref.h;
      const [a, b] = [at(ref, t), at(half, t)];
      expect(Math.abs(a[0] - b[0])).toBeLessThanOrEqual(0.1 * w0v(b[0]));
      expect(Math.abs(a[1] - b[1])).toBeLessThanOrEqual(0.1 * w0v(b[1]));
    }
  });

  it.each(CADENCES)("holds the core within W0 of the reference at every host step of %s s, classic's distance recorded", (h) => {
    const circuit = board(kind);
    const classic = new SimEngine();
    classic.load(circuit);
    const core = new CoreEngine();
    core.load(circuit);
    const steps = Math.round(T_END / h);
    let worst = 0;
    let classicWorst = 0;
    let swing = 0;
    for (let k = 1; k <= steps; k++) {
      const t = Math.min(k * h, T_END);
      classic.step(h);
      core.advance(t);
      const [vc, vb] = at(ref, t);
      const want = { q1: em(pol, va, vc, vb, ve)[0], rc: Math.abs(npn ? 5 - vc : vc) / 1e3, rb: Math.abs(vin - vb) / 100e3 };
      const [ki, ci] = [core.getElementI(), classic.getElementI()];
      for (const [id, w] of Object.entries(want)) {
        const got = id === "q1" ? ki[id] ?? Number.NaN : Math.abs(ki[id] ?? Number.NaN);
        const off = Math.abs(got - w) / w0i(w);
        expect(off, `t ${t} ${id}: core ${got} reference ${w}`).toBeLessThanOrEqual(1);
        worst = Math.max(worst, off);
        const cl = id === "q1" ? ci[id] ?? Number.NaN : Math.abs(ci[id] ?? Number.NaN);
        classicWorst = Math.max(classicWorst, Math.abs(cl - w) / w0i(w));
      }
      // The collector voltage the load current implies.
      const vcCore = npn ? 5 - Math.abs(ki.rc ?? Number.NaN) * 1e3 : Math.abs(ki.rc ?? Number.NaN) * 1e3;
      expect(Math.abs(vcCore - vc), `t ${t} collector: core ${vcCore} reference ${vc}`).toBeLessThanOrEqual(w0v(vc));
      swing = Math.max(swing, Math.abs(ki.q1 ?? 0));
    }
    // The fixture moves: the collector current crosses milliamps.
    expect(swing).toBeGreaterThan(1e-3);
    if (h === 1e-3) expect(classicWorst, "the divergence row: classic is off the reference at 1 ms").toBeGreaterThan(1);
    console.log(`${kind} at ${h} s: core worst ${worst.toFixed(3)} W0; classic (divergence row) worst ${classicWorst.toFixed(1)} W0, |Ic| up to ${swing.toExponential(3)} A`);
    core.dispose();
  });
});
