/**
 * Ruling R174 (2026-12-13; R122 the precedent): where classic is shown to be less accurate than an independent fine
 * reference, the core is judged against the fine reference, not classic, and classic's distance is recorded as a
 * divergence row.
 *
 * An entry opts in with `CorpusEntry.fineReference`. On the stimuli path (run-entry.ts) the reference then:
 *  - holds EVERY core sample of every target it covers to the ordinary W0 tolerance (tolerance.ts): a core sample off
 *    the reference fails the entry, whether or not classic agrees with the core there;
 *  - explains a classic-against-core mismatch on a covered target where the core is within W0 of the reference,
 *    recording the reference, both engines' distances from it and the tolerance (`KnownDivergenceHit.richardson`'s
 *    fields, read as "R is the fine reference");
 *  - leaves every other mismatch (an uncovered target, a digital key) to the ordinary judging, untouched.
 * The reference refuses itself (throws) unless its run at h and at h/2 agree within 0.1 W0 at every sample.
 *
 * The one reference today, `diodeRectifierReference`, is the diode skeleton's (W3-D1b): a pulse source through a
 * junction into R parallel to a capacitor with its ESR and leakage, a switch adding a shunt resistor. It is written out
 * from the classic semantics spec (w3-classic-semantics.md 2.1: the guarded Shockley law at the ambient, vSat, the
 * 1e-12 junction GMIN and node shunt) and integrated by the trapezoid rule with Newton, never by either engine.
 */
import { buildCoreNodes, corePinKey } from "../../../src/core/compile/topology.js";
import { specsForComponent, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import type { StimulusStepSample } from "./stimuli.js";
import { AMP_ABS_TOL, AMP_REL_TOL, VOLT_ABS_TOL, VOLT_REL_TOL, withinTolerance } from "./tolerance.js";
import type { KnownDivergenceHit, Mismatch } from "./types.js";

export const R174_DIVERGENCE_ID = "r174-classic-off-fine-reference";
const R174_REF =
  "R174 (2026-12-13; R122 the precedent): where classic is shown to be less accurate than an independent fine reference, " +
  "the core is judged against the fine reference and classic's distance is recorded as a divergence row";

/** The reference's values at each requested sample, keyed as the samples key them (net id, element id). */
export interface FineReferenceValues {
  readonly netV: ReadonlyMap<string, readonly number[]>;
  readonly elementI: ReadonlyMap<string, readonly number[]>;
  /**
   * When set, a classic-against-core mismatch is explained only at a sample inside one of these windows (closed at
   * both ends); outside them it is left to the ordinary judging. Every core sample is held to the reference either way.
   */
  readonly windows?: readonly { readonly fromS: number; readonly untilS: number }[];
}

export interface FineReferenceSpec {
  readonly ruling: "R174";
  /** What the reference is and why classic is the less accurate engine on this circuit, with its numbers. */
  readonly reason: string;
  /** The reference at each sample (the samples' own instants and phases), every covered target. */
  readonly evaluate: (circuit: SimCircuit, samples: readonly Pick<StimulusStepSample, "simTime" | "phaseIndex">[]) => FineReferenceValues;
}

/** The diode skeleton's parts, by component id. */
export interface DiodeRectifierParts {
  readonly source: string;
  readonly diode: string;
  readonly load: string;
  readonly capacitor: string;
  readonly switch: string;
  readonly shunt: string;
  /** The phase indices in which the switch is closed (its `set`s land at those phases' starts). */
  readonly closedPhases: readonly number[];
  /** The instants the switch's state changes (the phase boundaries), which the integration lands on. */
  readonly edgesS: readonly number[];
}

const BOLTZMANN_OVER_Q = 8.617333262145e-5;
const GMIN = 1e-12;
const NODE_SHUNT = 1e-12;

function num(v: unknown, fallback: number): number {
  const n = Number(v ?? fallback);
  return Number.isFinite(n) ? n : fallback;
}

export function diodeRectifierReference(parts: DiodeRectifierParts): FineReferenceSpec["evaluate"] {
  return (circuit, samples) => {
    const comp = (id: string) => {
      const c = circuit.components.find((x) => x.id === id);
      if (!c) throw new Error(`fine reference: no component "${id}"`);
      return c;
    };
    const d = comp(parts.diode);
    const dp = (d.params ?? {}) as Record<string, unknown>;
    const specs = specsForComponent(d) as Record<string, unknown> | undefined;
    // The spec's defaults (2.1): vf from params, then specs, then 0.7; n 1; iRated from params, then specs.if_max, then 0.1.
    const vf = num(dp.vf ?? specs?.vf, 0.7);
    const n = num(dp.n, 1);
    const iRated = num(dp.iRated ?? specs?.if_max, 0.1);
    const ambient = circuit.environment?.temperatureC ?? 25;
    const vtn = n * BOLTZMANN_OVER_Q * (ambient + 273.15);
    const vf_t = Math.max(vf - 0.002 * (ambient - 25), 0.05);
    const is = iRated * Math.exp(-vf_t / vtn);
    const vsat = Math.min(Math.max(40 * vtn, vf_t + 5 * vtn), 80 * vtn);
    const id = (v: number) => {
      const e = Math.exp(Math.min(v, vsat) / vtn);
      return is * (e - 1) + (is * e / vtn) * Math.max(0, v - vsat) + GMIN * v;
    };
    const did = (v: number) => (is * Math.exp(Math.min(v, vsat) / vtn)) / vtn + GMIN;
    const sp = (comp(parts.source).params ?? {}) as Record<string, unknown>;
    const [v1, v2, td, tr, tf, pw, per] = [num(sp.v1, 0), num(sp.v2, 5), num(sp.td, 0), num(sp.tr, 0), num(sp.tf, 0), num(sp.pw, 0), num(sp.per, 0)];
    const vs = (t: number) => {
      if (t < td) return v1;
      const tc = per > 0 ? (t - td) % per : t - td;
      if (tc < tr) return v1 + ((v2 - v1) * tc) / tr;
      if (tc < tr + pw) return v2;
      if (tc < tr + pw + tf) return v2 - ((v2 - v1) * (tc - tr - pw)) / tf;
      return v1;
    };
    const rLoad = num((comp(parts.load).params as Record<string, unknown>)?.resistance, NaN);
    const rShunt = num((comp(parts.shunt).params as Record<string, unknown>)?.resistance, NaN);
    const cp = (comp(parts.capacitor).params ?? {}) as Record<string, unknown>;
    const c = num(cp.capacitance, NaN);
    const esr = num(cp.esr, 0);
    const leak = num(cp.leakageResistance, 0);
    if (!(esr > 0)) throw new Error("fine reference: the diode rectifier's reference is written for a capacitor with ESR");
    const gLeak = leak > 0 ? 1 / leak : 0;
    // The switch's state over (edge_k, edge_k+1]: closed in the phases that close it.
    const edges = [...parts.edgesS].sort((a, b) => a - b);
    const phaseAt = (t: number) => edges.filter((e) => t > e + 1e-15).length;
    const gAt = (phase: number) => 1 / rLoad + (parts.closedPhases.includes(phase) ? 1 / rShunt : 0) + gLeak + NODE_SHUNT;

    const run = (h: number) => {
      const order = samples.map((s, k) => k).sort((a, b) => samples[a]!.simTime - samples[b]!.simTime);
      const out = samples.map(() => ({ v: 0, vc: 0, id: 0 }));
      // The node at fixed vc: KCL `Id(vs - v) = g v + (v - vc) / esr`, by Newton.
      const node = (t: number, g: number, vc: number, v0: number) => {
        let v = v0;
        for (let it = 0; it < 100; it++) {
          const f = id(vs(t) - v) - g * v - (v - vc) / esr;
          const df = -did(vs(t) - v) - g - 1 / esr;
          const dv = f / df;
          v -= dv;
          if (Math.abs(dv) < 1e-15) break;
        }
        return v;
      };
      let t = 0;
      let vc = 0;
      let v = node(0, gAt(0), 0, 0);
      const stops = [...edges];
      for (const k of order) {
        const s = samples[k]!;
        while (t < s.simTime - 1e-15) {
          const nextEdge = stops.find((e) => e > t + 1e-15) ?? Infinity;
          const tn = Math.min(t + h, s.simTime, nextEdge);
          const hh = tn - t;
          const g = gAt(phaseAt(tn));
          const i0 = (v - vc) / esr;
          // Trapezoid on vc, the node's KCL at tn: a 2x2 Newton in (vc, v).
          let a = vc;
          let x = v;
          for (let it = 0; it < 100; it++) {
            const g1 = a - vc - ((hh / 2) * (i0 + (x - a) / esr)) / c;
            const g2 = id(vs(tn) - x) - g * x - (x - a) / esr;
            const j11 = 1 + hh / 2 / esr / c;
            const j12 = -hh / 2 / esr / c;
            const j21 = 1 / esr;
            const j22 = -did(vs(tn) - x) - g - 1 / esr;
            const det = j11 * j22 - j12 * j21;
            const da = (g1 * j22 - j12 * g2) / det;
            const dx = (j11 * g2 - j21 * g1) / det;
            a -= da;
            x -= dx;
            if (Math.abs(da) < 1e-15 && Math.abs(dx) < 1e-15) break;
          }
          t = tn;
          vc = a;
          v = x;
        }
        // At the sample, the node in the sample's own phase (a sample on an edge reads the phase it was taken in).
        const vAt = node(t, gAt(s.phaseIndex), vc, v);
        out[k] = { v: vAt, vc, id: id(vs(t) - vAt) };
      }
      return out;
    };
    const fine = run(1e-8);
    const half = run(5e-9);
    fine.forEach((f, k) => {
      const w0 = VOLT_ABS_TOL + VOLT_REL_TOL * Math.abs(half[k]!.v);
      if (!(Math.abs(f.v - half[k]!.v) <= 0.1 * w0)) {
        throw new Error(`fine reference: h and h/2 disagree by ${(Math.abs(f.v - half[k]!.v) / w0).toFixed(3)} W0 at t=${samples[k]!.simTime}`);
      }
    });
    const built = buildCoreNodes(circuit);
    const netOf = (component: string, pin: string) => {
      const node = built.pinNode.get(corePinKey(component, pin));
      const net = node === undefined ? null : built.netIdOfNode[node];
      if (!net) throw new Error(`fine reference: ${component}.${pin} does not resolve to a net`);
      return net;
    };
    const closed = (k: number) => parts.closedPhases.includes(samples[k]!.phaseIndex);
    // The shunt's top node: the junction's node through the closed switch, the datum's through the shunt when open.
    const netV = new Map<string, number[]>([
      [netOf(parts.diode, "k"), half.map((r) => r.v)],
      [netOf(parts.shunt, "a"), half.map((r, k) => (closed(k) ? r.v : 0))],
    ]);
    const elementI = new Map<string, number[]>([
      [parts.diode, half.map((r) => r.id)],
      [parts.source, half.map((r) => -r.id)],
      [parts.load, half.map((r) => r.v / rLoad)],
      [parts.capacitor, half.map((r) => (r.v - r.vc) / esr + gLeak * r.v)],
      [parts.shunt, half.map((r, k) => (closed(k) ? r.v / rShunt : 0))],
      [parts.switch, half.map((r, k) => (closed(k) ? r.v / rShunt : 0))],
    ]);
    return { netV, elementI };
  };
}

/** The thermistor skeleton's parts, by component id. */
export interface ThermistorDividerParts {
  readonly source: string;
  readonly fixed: string;
  readonly thermistor: string;
  /** The thermistor's ambient in each phase (a phase's `set` of `tempC` lands at its start). */
  readonly ambientByPhase: readonly number[];
  /** The instants the phases begin, after the first. */
  readonly edgesS: readonly number[];
}

/**
 * P0-MAG: the thermistor skeleton's reference, a source `V` through `R` into an NTC whose body follows the limit of
 * classic's lag as its step goes to 0 (spec 9.4: `T` relaxes toward `ambient + P/d` with `tau`, `P = v^2 / R(T)`,
 * `R(T) = max(1, rNominal exp(beta (1/T - 1/T0)))`):
 *
 *   dT/dt = (ambient + v(T)^2 / (R(T) d) - T) / tau,  v(T) = V R(T) / (R + R(T)),
 *
 * with the ambient stepping at the phase edges, integrated by RK4 (edges landed on). Classic stamps the body committed
 * a step earlier, so its divider lags a whole host step behind each ambient move (n1 255 W0 at 11 ms on the
 * skeleton); the reference is neither engine's.
 */
export function thermistorDividerReference(parts: ThermistorDividerParts): FineReferenceSpec["evaluate"] {
  return (circuit, samples) => {
    const params = (id: string) => {
      const c = circuit.components.find((x) => x.id === id);
      if (!c) throw new Error(`fine reference: no component "${id}"`);
      return (c.params ?? {}) as Record<string, unknown>;
    };
    const v = num(params(parts.source).voltage, NaN);
    const rf = num(params(parts.fixed).resistance, NaN);
    const tp = params(parts.thermistor);
    const rNominal = num(tp.rNominal, 10_000);
    const beta = num(tp.beta, 3950);
    const d = Math.max(1e-6, num(tp.dissipationFactor, 0.007));
    const tau = Math.max(1e-6, num(tp.thermalTau, 15));
    const rOf = (t: number) => Math.max(1, rNominal * Math.exp(beta * (1 / (t + 273.15) - 1 / 298.15)));
    const node = (t: number) => (v * rOf(t)) / (rf + rOf(t));
    const edges = [...parts.edgesS].sort((a, b) => a - b);
    const phaseAt = (t: number) => edges.filter((e) => t > e + 1e-15).length;
    const slope = (amb: number, t: number) => {
      const vn = node(t);
      return (amb + (vn * vn) / rOf(t) / d - t) / tau;
    };
    const run = (h: number) => {
      const order = samples.map((_, k) => k).sort((a, b) => samples[a]!.simTime - samples[b]!.simTime);
      const out = samples.map(() => 0);
      let time = 0;
      let temp = parts.ambientByPhase[0]!;
      for (const k of order) {
        const s = samples[k]!;
        while (time < s.simTime - 1e-15) {
          const nextEdge = edges.find((e) => e > time + 1e-15) ?? Infinity;
          const tn = Math.min(time + h, s.simTime, nextEdge);
          const hh = tn - time;
          const amb = parts.ambientByPhase[phaseAt(tn)]!;
          const k1 = slope(amb, temp);
          const k2 = slope(amb, temp + 0.5 * hh * k1);
          const k3 = slope(amb, temp + 0.5 * hh * k2);
          const k4 = slope(amb, temp + hh * k3);
          temp += (hh / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
          time = tn;
        }
        out[k] = temp;
      }
      return out;
    };
    const fine = run(tau / 400);
    const half = run(tau / 800);
    fine.forEach((f, k) => {
      const w0 = VOLT_ABS_TOL + VOLT_REL_TOL * Math.abs(node(half[k]!));
      if (!(Math.abs(node(f) - node(half[k]!)) <= 0.1 * w0)) {
        throw new Error(`fine reference: h and h/2 disagree by ${(Math.abs(node(f) - node(half[k]!)) / w0).toFixed(3)} W0 at t=${samples[k]!.simTime}`);
      }
    });
    const built = buildCoreNodes(circuit);
    const net = built.netIdOfNode[built.pinNode.get(corePinKey(parts.thermistor, "a"))!];
    if (!net) throw new Error(`fine reference: ${parts.thermistor}.a does not resolve to a net`);
    const current = half.map((t) => node(t) / rOf(t));
    return {
      netV: new Map([[net, half.map(node)]]),
      elementI: new Map<string, number[]>([
        [parts.thermistor, current],
        [parts.fixed, current],
        [parts.source, current.map((i) => -i)],
      ]),
    };
  };
}


/** The triac skeleton's parts, by component id: the source drives the load into mt2, mt1 is the source's return. */
export interface TriacLoadParts {
  readonly source: string;
  readonly load: string;
  readonly triac: string;
  readonly gateResistor: string;
  /** The gate drive's voltage in each phase (its sets land at the phases' starts). */
  readonly gateVolts: readonly number[];
  /** The instants the gate drive changes (the phase boundaries), which the integration lands on. */
  readonly edgesS: readonly number[];
}

/** Classic's `THYRISTOR_BLOCKING_G` (model-families.ts): the blocking leak, mt1 to mt2. */
const TRIAC_BLOCKING_G = 1e-9;

/**
 * Q-W3-28 (W3-F): the triac skeleton's truth. The circuit has no storage, so at every instant the load node is a closed
 * form of the source and the latch: blocking `n1 = vs / (1 + R gOff)`, conducting `n1 = (vs / R - pol vtm / ron) /
 * (1 / R + 1 / ron)` (`pol = +1` for mt1 -> mt2, the reverse quadrant here, where `n1 < 0`). The latch is the triac's
 * law (w3-classic-semantics: classic's `commitState`, the trigger and drop-out rules the core's `regime_of` reads) applied
 * continuously: walked on a grid of h and h/2, each point settled to the regime the law holds there, so a commutation
 * lands within h of its closed-form instant (|vs| = vtm on an edge with the gate driven, the reverse current under ih
 * without it). The gate's operating point is the anti-parallel guarded Shockley pair through its resistor, per phase.
 *
 * The windows: from each commutation to the end of the accepted step after the one it falls in. Classic commits a latch
 * at the end of a step, one change per step, so the step a commutation falls in is solved under the old regime and,
 * where a drop-out and a refire share that step, the next accepted step blocks. Outside them classic must agree.
 */
export function triacLoadReference(parts: TriacLoadParts): FineReferenceSpec["evaluate"] {
  return (circuit, samples) => {
    const comp = (id: string) => {
      const c = circuit.components.find((x) => x.id === id);
      if (!c) throw new Error(`fine reference: no component "${id}"`);
      return c;
    };
    const tp = (comp(parts.triac).params ?? {}) as Record<string, unknown>;
    // Classic's thyristorParams floors and defaults.
    const vgt = Math.max(0.3, num(tp.vgt, 0.7));
    const igt = Math.max(1e-6, num(tp.igt, 0.005));
    const ih = Math.max(1e-6, num(tp.ih, 0.005));
    const vtm = Math.max(0.1, num(tp.vtm, 1.2));
    const ron = Math.max(1e-3, num(tp.ron, 0.1));
    const ambient = circuit.environment?.temperatureC ?? 25;
    const vt = BOLTZMANN_OVER_Q * (ambient + 273.15);
    const isG = igt * Math.exp(-vgt / vt);
    const vsatG = Math.min(Math.max(40 * vt, vgt + 5 * vt), 700 * vt);
    const jg = (v: number) => {
      const e = Math.exp(Math.min(v, vsatG) / vt);
      return isG * (e - 1) + ((isG * e) / vt) * Math.max(0, v - vsatG);
    };
    const rGate = num((comp(parts.gateResistor).params as Record<string, unknown>)?.resistance, NaN);
    // The gate's operating point by bisection: (vDrive - vg) / rGate = jg(vg) - jg(-vg), monotone in vg.
    const driven = parts.gateVolts.map((vDrive) => {
      let lo = Math.min(0, vDrive);
      let hi = Math.max(0, vDrive);
      for (let it = 0; it < 200; it++) {
        const mid = (lo + hi) / 2;
        if ((vDrive - mid) / rGate - (jg(mid) - jg(-mid)) > 0) lo = mid;
        else hi = mid;
      }
      const vg = (lo + hi) / 2;
      const ig = jg(vg) - jg(-vg);
      return Math.abs(ig) >= igt && Math.abs(vg) >= vgt;
    });
    const sp = (comp(parts.source).params ?? {}) as Record<string, unknown>;
    const [v1, v2, td, tr, tf, pw, per] = [num(sp.v1, 0), num(sp.v2, 5), num(sp.td, 0), num(sp.tr, 0), num(sp.tf, 0), num(sp.pw, 0), num(sp.per, 0)];
    const vs = (t: number) => {
      if (t < td) return v1;
      const tc = per > 0 ? (t - td) % per : t - td;
      if (tc < tr) return v1 + ((v2 - v1) * tc) / tr;
      if (tc < tr + pw) return v2;
      if (tc < tr + pw + tf) return v2 - ((v2 - v1) * (tc - tr - pw)) / tf;
      return v1;
    };
    const rLoad = num((comp(parts.load).params as Record<string, unknown>)?.resistance, NaN);
    const pol = (regime: number) => (regime === 2 ? -1 : 1);
    // n1 (mt2; mt1 is the datum) under `regime`, and the principal current mt1 -> mt2.
    const n1Of = (v: number, regime: number) =>
      regime === 0 ? v / (1 + rLoad * TRIAC_BLOCKING_G) : (v / rLoad - (pol(regime) * vtm) / ron) / (1 / rLoad + 1 / ron);
    const principal = (n1: number, regime: number) => (regime === 0 ? -n1 * TRIAC_BLOCKING_G : (-n1 - pol(regime) * vtm) / ron);
    const settle = (t: number, gate: boolean, from: number) => {
      let regime = from;
      for (let it = 0; it < 4; it++) {
        const n1 = n1Of(vs(t), regime);
        let next = regime;
        if (regime === 0) {
          if (gate && Math.abs(n1) > vtm) next = -n1 >= 0 ? 1 : 2;
        } else {
          const pi = pol(regime) * principal(n1, regime);
          if (pi < ih && !(gate && pi > 0)) next = 0;
        }
        if (next === regime) return regime;
        regime = next;
      }
      throw new Error(`fine reference: the triac's latch does not settle at t=${t}`);
    };
    const edges = [...parts.edgesS].sort((a, b) => a - b);
    const phaseAt = (t: number) => edges.filter((e) => t > e + 1e-15).length;
    const run = (h: number) => {
      const order = samples.map((_, k) => k).sort((a, b) => samples[a]!.simTime - samples[b]!.simTime);
      const regimes = samples.map(() => 0);
      const commutations: number[] = [];
      let t = 0;
      let regime = settle(0, driven[0]!, 0);
      for (const k of order) {
        const s = samples[k]!;
        while (t < s.simTime - 1e-15) {
          const nextEdge = edges.find((e) => e > t + 1e-15) ?? Infinity;
          const tn = Math.min(t + h, s.simTime, nextEdge);
          const next = settle(tn, driven[phaseAt(tn)]!, regime);
          if (next !== regime) commutations.push(tn);
          regime = next;
          t = tn;
        }
        // At the sample, the latch in the sample's own phase (a sample on an edge reads the phase it was taken in).
        regimes[k] = settle(t, driven[s.phaseIndex]!, regime);
      }
      return { regimes, commutations };
    };
    const fine = run(1e-8);
    const half = run(5e-9);
    fine.regimes.forEach((r, k) => {
      if (r !== half.regimes[k]) throw new Error(`fine reference: h and h/2 disagree on the triac's regime at t=${samples[k]!.simTime}`);
    });
    if (fine.commutations.length !== half.commutations.length || fine.commutations.some((t, i) => Math.abs(t - half.commutations[i]!) > 1e-8)) {
      throw new Error("fine reference: h and h/2 disagree on the triac's commutations");
    }
    const n1 = samples.map((s, k) => n1Of(vs(s.simTime), half.regimes[k]!));
    const it = samples.map((s, k) => principal(n1[k]!, half.regimes[k]!));
    const built = buildCoreNodes(circuit);
    const node = built.pinNode.get(corePinKey(parts.triac, "mt2"));
    const net = node === undefined ? null : built.netIdOfNode[node];
    if (!net) throw new Error(`fine reference: ${parts.triac}.mt2 does not resolve to a net`);
    const times = [...new Set(samples.map((s) => s.simTime))].sort((a, b) => a - b);
    const windows = half.commutations.map((c) => {
      const j = times.findIndex((t) => t >= c - 1e-15);
      return { fromS: c, untilS: j < 0 ? c : times[Math.min(j + 1, times.length - 1)]! };
    });
    const iLoad = samples.map((s, k) => (vs(s.simTime) - n1[k]!) / rLoad);
    const netV = new Map<string, number[]>([[net, n1]]);
    const elementI = new Map<string, number[]>([
      [parts.triac, it],
      [parts.load, iLoad],
      [parts.source, iLoad.map((i) => -i)],
    ]);
    return { netV, elementI, windows };
  };
}

function tolerances(category: "netV" | "elementI"): [number, number] {
  return category === "netV" ? [VOLT_ABS_TOL, VOLT_REL_TOL] : [AMP_ABS_TOL, AMP_REL_TOL];
}

/**
 * Judges the core's samples against `spec`'s reference and splits `mismatches`: `explained` (a covered target where the
 * core is within W0 of the reference, classic's distance recorded), `remaining` (everything else, judged as before),
 * and `coreOff` (a core sample of a covered target off the reference by more than W0, a failure of its own).
 */
export function judgeFineReference(
  spec: FineReferenceSpec,
  circuit: SimCircuit,
  coreSamples: readonly StimulusStepSample[],
  mismatches: readonly Mismatch[],
): { explained: KnownDivergenceHit[]; remaining: Mismatch[]; coreOff: Mismatch[] } {
  const ref = spec.evaluate(circuit, coreSamples);
  const coreOff: Mismatch[] = [];
  const at = new Map<string, number>();
  coreSamples.forEach((s, k) => at.set(`${s.phaseIndex}\u0000${s.simTime}`, k));
  for (const category of ["netV", "elementI"] as const) {
    const [abs, rel] = tolerances(category);
    for (const [key, values] of ref[category]) {
      coreSamples.forEach((s, k) => {
        const core = s[category][key];
        const want = values[k]!;
        if (core === undefined || !withinTolerance(core, want, abs, rel)) {
          // A core-against-model check (types.ts's `sidecar`): classicValue holds the reference, and nothing explains it away.
          coreOff.push({ category: "sidecar", id: `R174 ${category} ${key}`, sampleTime: s.simTime, phaseIndex: s.phaseIndex, classicValue: want, coreValue: core, detail: `R174: the core's ${category} "${key}" off the fine reference by more than W0` });
        }
      });
    }
  }
  const explained: KnownDivergenceHit[] = [];
  const remaining: Mismatch[] = [];
  for (const m of mismatches) {
    const values = m.category === "netV" || m.category === "elementI" ? ref[m.category].get(m.id) : undefined;
    const k = at.get(`${m.phaseIndex}\u0000${m.sampleTime}`);
    const inWindow = !ref.windows || ref.windows.some((w) => m.sampleTime >= w.fromS && m.sampleTime <= w.untilS);
    if (!values || k === undefined || !inWindow || typeof m.coreValue !== "number" || typeof m.classicValue !== "number") {
      remaining.push(m);
      continue;
    }
    const [abs, rel] = tolerances(m.category as "netV" | "elementI");
    const reference = values[k]!;
    if (!withinTolerance(m.coreValue, reference, abs, rel)) {
      remaining.push(m);
      continue;
    }
    const tolerance = abs + rel * Math.abs(reference);
    const coreError = Math.abs(m.coreValue - reference);
    const classicError = Math.abs(m.classicValue - reference);
    explained.push({
      mismatch: m,
      divergenceId: R174_DIVERGENCE_ID,
      decisionRef: R174_REF,
      reason: `${spec.reason} At t=${m.sampleTime} "${m.id}": reference ${reference}, core ${(coreError / tolerance).toFixed(3)} W0 off it, classic ${(classicError / tolerance).toFixed(1)} W0.`,
      richardson: { reference, coreError, classicError, tolerance },
    });
  }
  return { explained, remaining, coreOff };
}

/**
 * W3-O4: one op-amp unit in a resistor network (a non-inverting amplifier, `rf` from OUT to IN- and `rg` from IN- to
 * ground, or a follower with neither), its IN+ on a source stepped per phase. The law is classic's (w3o NOTES "Classic's
 * op-amp law"; AR:144-200, EL:1351-1407) taken to its continuous limit: the gain stage `p` follows `T = A (V+ - V-)`
 * through the single pole `w_p = 2 pi GBW / A`, its rate clamped to the slew rate, `p` held inside `[GND + low,
 * VCC - high]`; the output is `p` behind `R_out`, so with the network's load `R_l = rf + rg` the output is `k p`, `k =
 * R_l / (R_l + R_out)`. Between edges the unit's own equation `dp/dt = sat_SR(K (p_inf - p))` is linear, `K = w_p (1 +
 * A beta k)`, `p_inf = A V+ / (1 + A beta k)`, and is solved exactly (the slew ramp to the boundary `|K (p_inf - p)| =
 * SR`, then the exponential, then the rail), never by either engine. Classic's backward Euler on that pole at its fixed
 * sample step (1 ms, `lambda = w_p h = 0.063` on an lm358) leaves `1 / (1 + lambda (1 + A beta k))` of each edit's step
 * at the next sample (8.3e-4 V of a 2.6 V step at gain 2): the R174 case.
 */
export interface OpAmpUnitParts {
  /** The op-amp, its pins of the unit (dual pin names), the supply source and the input source. */
  readonly amp: string;
  readonly out: string;
  readonly inMinus: string;
  readonly supply: string;
  readonly input: string;
  /** The feedback (OUT to IN-) and gain (IN- to ground) resistors; both absent for a follower. */
  readonly rf?: string;
  readonly rg?: string;
  /** The input source's voltage in each phase (its `set`s land at the phases' starts). */
  readonly inputByPhase: readonly number[];
  /** The phase boundaries, s. */
  readonly edgesS: readonly number[];
  /** Classic's model figures (AR:75-137; the catalog's headroom and package quiescent current). */
  readonly law: { a: number; gbwHz: number; slew: number; rOut: number; headroomHigh: number; headroomLow: number; iq: number; iSrc: number; iSnk: number };
}

export function opAmpUnitReference(parts: OpAmpUnitParts): FineReferenceSpec["evaluate"] {
  return (circuit, samples) => {
    const comp = (id: string) => {
      const c = circuit.components.find((x) => x.id === id);
      if (!c) throw new Error(`fine reference: no component "${id}"`);
      return c;
    };
    const res = (id: string | undefined) => (id === undefined ? NaN : num((comp(id).params as Record<string, unknown>)?.resistance, NaN));
    const vs = num((comp(parts.supply).params as Record<string, unknown>)?.voltage, NaN);
    comp(parts.amp);
    const { a, gbwHz, slew, rOut, headroomHigh, headroomLow, iq, iSrc, iSnk } = parts.law;
    const follower = parts.rf === undefined && parts.rg === undefined;
    const rl = follower ? Infinity : res(parts.rf) + res(parts.rg);
    const beta = follower ? 1 : res(parts.rg) / rl;
    const k = follower ? 1 : rl / (rl + rOut);
    if (!(rl > 0) || !(beta > 0 && beta <= 1) || !(vs > 0)) throw new Error("fine reference: the op-amp unit's network or supply is not readable");
    const vLow = headroomLow;
    const vHigh = vs - headroomHigh;
    const wp = (2 * Math.PI * gbwHz) / a;
    const kk = wp * (1 + a * beta * k);
    const edges = [...parts.edgesS].sort((x, y) => x - y);
    const phaseAt = (t: number) => edges.filter((e) => t > e + 1e-15).length;
    const pInf = (phase: number) => (a * parts.inputByPhase[phase]!) / (1 + a * beta * k);
    const clampRail = (p: number) => Math.min(Math.max(p, vLow), vHigh);
    // One exact interval of length h in one phase: the slew ramp to its boundary, the exponential, the rail.
    const advance = (p: number, phase: number, h: number) => {
      const target = pInf(phase);
      const boundary = slew / kk; // |p_inf - p| above this slews
      let left = h;
      if (Math.abs(target - p) > boundary) {
        const dir = Math.sign(target - p);
        const pb = target - dir * boundary;
        const tb = Math.abs(pb - p) / slew;
        if (tb >= left) return clampRail(p + dir * slew * left);
        p = pb;
        left -= tb;
      }
      return clampRail(target + (p - target) * Math.exp(-kk * left));
    };
    const run = (h: number) => {
      const order = samples.map((_, i) => i).sort((x, y) => samples[x]!.simTime - samples[y]!.simTime);
      const out = samples.map(() => 0);
      let t = 0;
      let p = clampRail(pInf(0)); // the load's operating point, GBW and slew off (AR:785-790)
      for (const i of order) {
        const s = samples[i]!;
        while (t < s.simTime - 1e-15) {
          const nextEdge = edges.find((e) => e > t + 1e-15) ?? Infinity;
          const tn = Math.min(t + h, s.simTime, nextEdge);
          p = advance(p, phaseAt(tn), tn - t);
          t = tn;
        }
        out[i] = p;
      }
      return out;
    };
    const fine = run(1e-7);
    const half = run(5e-8);
    fine.forEach((f, i) => {
      const w0 = VOLT_ABS_TOL + VOLT_REL_TOL * Math.abs(half[i]!);
      if (!(Math.abs(f - half[i]!) <= 0.1 * w0)) {
        throw new Error(`fine reference: h and h/2 disagree by ${(Math.abs(f - half[i]!) / w0).toFixed(3)} W0 at t=${samples[i]!.simTime}`);
      }
    });
    const vo = half.map((p) => k * p);
    const iOut = follower ? vo.map(() => 0) : vo.map((v) => v / rl); // out of the unit's output, into the network
    iOut.forEach((i, n) => {
      if (i > iSrc || -i > iSnk) throw new Error(`fine reference: the op-amp unit reaches its current limit at t=${samples[n]!.simTime}`);
    });
    const built = buildCoreNodes(circuit);
    const netOf = (component: string, pin: string) => {
      const node = built.pinNode.get(corePinKey(component, pin));
      const net = node === undefined ? null : built.netIdOfNode[node];
      if (!net) throw new Error(`fine reference: ${component}.${pin} does not resolve to a net`);
      return net;
    };
    const netV = new Map<string, number[]>([[netOf(parts.amp, parts.out), vo]]);
    if (!follower) netV.set(netOf(parts.amp, parts.inMinus), vo.map((v) => beta * v));
    const elementI = new Map<string, number[]>([
      [parts.amp, iOut.map((i) => -i)], // classic's branch x_k: the current INTO the output
      [parts.input, iOut.map(() => 0)],
      [parts.supply, iOut.map((i) => -(iq + i))],
    ]);
    if (!follower) {
      elementI.set(parts.rf!, iOut);
      elementI.set(parts.rg!, iOut);
    }
    return { netV, elementI };
  };
}

// ---- P0MAG3: exact references for the linear magnetics skeletons ----------------------------------------------------

type Mat = number[][];

function matMul(a: Mat, b: Mat): Mat {
  const n = a.length;
  const m = b[0]!.length;
  const out: Mat = a.map(() => new Array<number>(m).fill(0));
  for (let i = 0; i < n; i++) for (let k = 0; k < b.length; k++) {
    const aik = a[i]![k]!;
    if (aik !== 0) for (let j = 0; j < m; j++) out[i]![j]! += aik * b[k]![j]!;
  }
  return out;
}

/**
 * `exp(a h)` by balancing (a diagonal similarity that evens each state's row and column, so a capacitor's volts beside
 * an inductor's amps do not set the scaling), then scaling and squaring on 30 Taylor terms.
 */
function expm(a: Mat, h: number): Mat {
  const n = a.length;
  const d = new Array<number>(n).fill(1);
  const bal = () => a.map((row, i) => row.map((v, j) => (v * h * d[j]!) / d[i]!));
  for (let pass = 0; pass < 20; pass++) {
    const m = bal();
    for (let i = 0; i < n; i++) {
      let r = 0;
      let c = 0;
      for (let j = 0; j < n; j++) if (j !== i) { r += Math.abs(m[i]![j]!); c += Math.abs(m[j]![i]!); }
      if (r > 0 && c > 0) d[i]! *= Math.sqrt(r / c);
    }
  }
  const m = bal();
  const norm = Math.max(...m.map((row) => row.reduce((acc, v) => acc + Math.abs(v), 0)));
  const sq = Math.max(0, Math.ceil(Math.log2(norm / 0.25)));
  const x = m.map((row) => row.map((v) => v / 2 ** sq));
  let term: Mat = x.map((row, i) => row.map((_, j) => (i === j ? 1 : 0)));
  let e: Mat = term.map((row) => [...row]);
  for (let k = 1; k <= 30; k++) {
    term = matMul(term, x).map((row) => row.map((v) => v / k));
    e = e.map((row, i) => row.map((v, j) => v + term[i]![j]!));
  }
  for (let k = 0; k < sq; k++) e = matMul(e, e);
  return e.map((row, i) => row.map((v, j) => (v * d[i]!) / d[j]!));
}

/** A pulse_source's value and the corners of its waveform up to `horizon` (spec: v1 before td, then tr, pw, tf, per). */
function pulseOf(params: Record<string, unknown>, horizon: number): { vs: (t: number) => number; corners: number[] } {
  const [v1, v2, td, tr, tf, pw, per] = [num(params.v1, 0), num(params.v2, 5), num(params.td, 0), num(params.tr, 0), num(params.tf, 0), num(params.pw, 0), num(params.per, 0)];
  const vs = (t: number) => {
    if (t < td) return v1;
    const tc = per > 0 ? (t - td) % per : t - td;
    if (tc < tr) return v1 + ((v2 - v1) * tc) / tr;
    if (tc < tr + pw) return v2;
    if (tc < tr + pw + tf) return v2 - ((v2 - v1) * (tc - tr - pw)) / tf;
    return v1;
  };
  const corners: number[] = [];
  for (let start = td; start <= horizon; start += per > 0 ? per : Infinity) {
    for (const c of [0, tr, tr + pw, tr + pw + tf]) if (start + c <= horizon) corners.push(start + c);
    if (!(per > 0)) break;
  }
  return { vs, corners };
}

/**
 * The exact solution of a linear circuit `x' = A_p x + b_p vs(t)` from rest, `vs` a pulse_source (linear between its
 * corners), the phase `p` changing at `edgesS`: each stretch between corners, edges and samples is stepped by
 * `exp(Aug dt)` of the augmented system `(x, vs, dvs/dt)`, which is exact for an input linear over the step; `dt` is
 * `h0` and the stretch's remainder. No integration error: the h and h/2 runs agree to rounding, which is checked.
 * Returns the state at each sample.
 */
function ltiFromRest(
  system: (phase: number) => { a: Mat; b: number[] },
  pulse: { vs: (t: number) => number; corners: number[] },
  edgesS: readonly number[],
  samples: readonly Pick<StimulusStepSample, "simTime" | "phaseIndex">[],
  h0: number,
): number[][] {
  const edges = [...edgesS].sort((x, y) => x - y);
  const phaseAt = (t: number) => edges.filter((e) => t > e + 1e-15).length;
  const n = system(0).a.length;
  const cache = new Map<string, Mat>();
  const phi = (phase: number, dt: number) => {
    const key = `${phase}:${dt}`;
    let f = cache.get(key);
    if (!f) {
      const { a, b } = system(phase);
      const aug: Mat = Array.from({ length: n + 2 }, (_, i) => new Array<number>(n + 2).fill(0));
      for (let i = 0; i < n; i++) {
        for (let j = 0; j < n; j++) aug[i]![j] = a[i]![j]!;
        aug[i]![n] = b[i]!;
      }
      aug[n]![n + 1] = 1;
      f = expm(aug, dt);
      cache.set(key, f);
    }
    return f;
  };
  const stops = [...new Set([...pulse.corners, ...edges, ...samples.map((s) => s.simTime)])].filter((t) => t > 0).sort((x, y) => x - y);
  const byTime = new Map<number, number[]>();
  let x = new Array<number>(n).fill(0);
  let t = 0;
  for (const stop of stops) {
    const phase = phaseAt(stop);
    const span = stop - t;
    const slope = (pulse.vs(stop - 1e-3 * span) - pulse.vs(t + 1e-3 * span)) / (0.998 * span);
    const steps = Math.floor(span / h0 + 1e-9);
    const rest = span - steps * h0;
    const z = new Array<number>(n + 2).fill(0);
    const advance = (f: Mat, dt: number) => {
      for (let i = 0; i < n; i++) z[i] = x[i]!;
      z[n] = pulse.vs(t + 1e-3 * dt) - slope * 1e-3 * dt;
      z[n + 1] = slope;
      const next = new Array<number>(n).fill(0);
      for (let i = 0; i < n; i++) {
        let acc = 0;
        for (let j = 0; j < n + 2; j++) acc += f[i]![j]! * z[j]!;
        next[i] = acc;
      }
      x = next;
      t += dt;
    };
    if (steps > 0) {
      const f = phi(phase, h0);
      for (let k = 0; k < steps; k++) advance(f, h0);
    }
    if (rest > 1e-15) advance(phi(phase, rest), rest);
    t = stop;
    byTime.set(stop, [...x]);
  }
  return samples.map((s) => (s.simTime > 0 ? byTime.get(s.simTime)! : new Array<number>(n).fill(0)));
}

function componentParams(circuit: SimCircuit, id: string): Record<string, unknown> {
  const c = circuit.components.find((x) => x.id === id);
  if (!c) throw new Error(`fine reference: no component "${id}"`);
  return (c.params ?? {}) as Record<string, unknown>;
}

function netOfPin(circuit: SimCircuit, component: string, pin: string): string {
  const built = buildCoreNodes(circuit);
  const node = built.pinNode.get(corePinKey(component, pin));
  const net = node === undefined ? null : built.netIdOfNode[node];
  if (!net) throw new Error(`fine reference: ${component}.${pin} does not resolve to a net`);
  return net;
}

/** Runs `outputs` on the h and h/2 states and refuses itself unless they agree within 0.1 W0 everywhere. */
function checkedOutputs(
  samples: readonly Pick<StimulusStepSample, "simTime" | "phaseIndex">[],
  run: (h: number) => number[][],
  h0: number,
  outputs: (x: number[], k: number) => { netV: Record<string, number>; elementI: Record<string, number> },
): FineReferenceValues {
  const fine = run(h0);
  const half = run(h0 / 2);
  const netV = new Map<string, number[]>();
  const elementI = new Map<string, number[]>();
  samples.forEach((s, k) => {
    const a = outputs(fine[k]!, k);
    const b = outputs(half[k]!, k);
    for (const [category, target, va, vb] of [
      ...Object.entries(b.netV).map(([id, v]) => ["netV", id, a.netV[id]!, v] as const),
      ...Object.entries(b.elementI).map(([id, v]) => ["elementI", id, a.elementI[id]!, v] as const),
    ]) {
      const [abs, rel] = category === "netV" ? [VOLT_ABS_TOL, VOLT_REL_TOL] : [AMP_ABS_TOL, AMP_REL_TOL];
      const w0 = abs + rel * Math.abs(vb);
      if (!(Math.abs(va - vb) <= 0.1 * w0)) throw new Error(`fine reference: h and h/2 disagree by ${(Math.abs(va - vb) / w0).toFixed(3)} W0 on ${target} at t=${s.simTime}`);
      const map = category === "netV" ? netV : elementI;
      if (!map.has(target)) map.set(target, new Array<number>(samples.length).fill(0));
      map.get(target)![k] = vb;
    }
  });
  return { netV, elementI };
}

/** A skeleton whose switch puts a shunt resistor across part of it in some phases. */
export interface SwitchedShuntParts {
  readonly source: string;
  readonly series: string;
  readonly magnetic: string;
  readonly load?: string;
  readonly switch: string;
  readonly shunt: string;
  /** The phase indices in which the switch is closed (its `set`s land at those phases' starts). */
  readonly closedPhases: readonly number[];
  /** The phase boundaries. */
  readonly edgesS: readonly number[];
}

/**
 * P0MAG3: the coupled_inductor skeleton's reference, exact (`ltiFromRest`): a pulse_source through `series` into
 * winding 1 (a1 to b1 on the source's minus), winding 2 (a2 to b2 on ground) into `load` with `shunt` across it while
 * the switch is closed. Winding equations `v1 = L1 di1/dt + M di2/dt`, `v2 = M di1/dt + L2 di2/dt`, `M = k sqrt(L1 L2)`
 * (k as the compiler clamps it), each winding's DCR in series, and the 1e-12 S node shunt on both winding nodes.
 */
export function coupledTransformerReference(parts: SwitchedShuntParts): FineReferenceSpec["evaluate"] {
  return (circuit, samples) => {
    const horizon = Math.max(0, ...samples.map((s) => s.simTime));
    const pulse = pulseOf(componentParams(circuit, parts.source), horizon);
    const rs = num(componentParams(circuit, parts.series).resistance, NaN);
    const rl = num(componentParams(circuit, parts.load!).resistance, NaN);
    const rx = num(componentParams(circuit, parts.shunt).resistance, NaN);
    const tp = componentParams(circuit, parts.magnetic);
    const l1 = Math.max(1e-12, num(tp.l1, 1e-3));
    const l2 = Math.max(1e-12, num(tp.l2, 1e-3));
    const k = Math.min(0.9999, Math.max(0, num(tp.k, 0.98)));
    const dcr1 = Math.max(0, num(tp.dcr1, 0));
    const dcr2 = Math.max(0, num(tp.dcr2, 0));
    const m = k * Math.sqrt(l1 * l2);
    const det = l1 * l2 - m * m;
    const inv = [[l2 / det, -m / det], [-m / det, l1 / det]];
    const g2 = (phase: number) => 1 / rl + (parts.closedPhases.includes(phase) ? 1 / rx : 0) + NODE_SHUNT;
    const a1 = 1 / (1 + rs * NODE_SHUNT);
    // v1 = a1 (vs - rs i1) at the winding's node, v2 = -i2 / g2; L i' = (v1 - dcr1 i1, v2 - dcr2 i2).
    const system = (phase: number) => {
      const d = [[-a1 * rs - dcr1, 0], [0, -1 / g2(phase) - dcr2]];
      return { a: matMul(inv, d), b: [inv[0]![0]! * a1, inv[1]![0]! * a1] };
    };
    const n1 = netOfPin(circuit, parts.magnetic, "a1");
    const n2 = netOfPin(circuit, parts.magnetic, "a2");
    const nx = netOfPin(circuit, parts.shunt, "a");
    const h0 = 1e-6;
    return checkedOutputs(samples, (h) => ltiFromRest(system, pulse, parts.edgesS, samples, h), h0, (x, idx) => {
      const s = samples[idx]!;
      const vs = pulse.vs(s.simTime);
      const v1 = a1 * (vs - rs * x[0]!);
      const v2 = -x[1]! / g2(s.phaseIndex);
      const closed = parts.closedPhases.includes(s.phaseIndex);
      const iSeries = (vs - v1) / rs;
      return {
        netV: { [n1]: v1, [n2]: v2, [nx]: closed ? v2 : 0 },
        elementI: { [parts.source]: -iSeries, [parts.series]: iSeries, [parts.magnetic]: x[0]!, [parts.load!]: v2 / rl, [parts.shunt]: closed ? v2 / rx : 0, [parts.switch]: closed ? v2 / rx : 0 },
      };
    });
  };
}

/**
 * P0MAG3: the inductor skeleton's reference, exact (`ltiFromRest`): a pulse_source through `series` into an inductor
 * (its DCR in series) to the source's minus, with `shunt` from the source across `series` while the switch is closed;
 * the 1e-12 S node shunt on the inductor's node.
 */
export function seriesInductorReference(parts: SwitchedShuntParts): FineReferenceSpec["evaluate"] {
  return (circuit, samples) => {
    const horizon = Math.max(0, ...samples.map((s) => s.simTime));
    const pulse = pulseOf(componentParams(circuit, parts.source), horizon);
    const r1 = num(componentParams(circuit, parts.series).resistance, NaN);
    const rx = num(componentParams(circuit, parts.shunt).resistance, NaN);
    const lp = componentParams(circuit, parts.magnetic);
    const l = Math.max(1e-12, num(lp.inductance, 1e-3));
    const dcr = Math.max(0, num(lp.dcr, 0));
    const gs = (phase: number) => 1 / r1 + (parts.closedPhases.includes(phase) ? 1 / rx : 0);
    // n = (gs vs - i) / (gs + G); L i' = n - dcr i.
    const system = (phase: number) => {
      const g = gs(phase);
      return { a: [[(-1 / (g + NODE_SHUNT) - dcr) / l]], b: [g / (g + NODE_SHUNT) / l] };
    };
    const nn = netOfPin(circuit, parts.magnetic, "a");
    const nx = netOfPin(circuit, parts.shunt, "a");
    return checkedOutputs(samples, (h) => ltiFromRest(system, pulse, parts.edgesS, samples, h), 1e-6, (x, idx) => {
      const s = samples[idx]!;
      const vs = pulse.vs(s.simTime);
      const g = gs(s.phaseIndex);
      const node = (g * vs - x[0]!) / (g + NODE_SHUNT);
      const closed = parts.closedPhases.includes(s.phaseIndex);
      const ix = closed ? (vs - node) / rx : 0;
      return {
        netV: { [nn]: node, [nx]: closed ? vs : node / (1 + rx * NODE_SHUNT) },
        elementI: { [parts.source]: -(vs - node) / r1 - ix, [parts.series]: (vs - node) / r1, [parts.shunt]: ix, [parts.switch]: ix, [parts.magnetic]: x[0]! },
      };
    });
  };
}

/**
 * P0MAG3: the crystal skeleton's reference, exact (`ltiFromRest`): a pulse_source through `series` into the crystal's
 * pin a, pin b into `load` to ground with `shunt` across it while the switch is closed. The crystal is classic's
 * decomposition (`crystalParams`): `Cs` with `rs` in series (a to m), `Ls` (m to b), `C0` (a to b); the 1e-12 S node
 * shunt on a and b. States: `vCs`, the motional current, `vC0`.
 */
export function seriesCrystalReference(parts: SwitchedShuntParts): FineReferenceSpec["evaluate"] {
  return (circuit, samples) => {
    const horizon = Math.max(0, ...samples.map((s) => s.simTime));
    const pulse = pulseOf(componentParams(circuit, parts.source), horizon);
    const rs = num(componentParams(circuit, parts.series).resistance, NaN);
    const rl = num(componentParams(circuit, parts.load!).resistance, NaN);
    const rx = num(componentParams(circuit, parts.shunt).resistance, NaN);
    // classic's crystalParams (model-families.ts), mirrored: importing it here reorders the device registry's module
    // initialisation for a file that imports this one first.
    const cp = componentParams(circuit, parts.magnetic);
    const omegaS = 2 * Math.PI * Math.max(1e-3, num(cp.fSeries, 1e6));
    const rsx = Math.max(1e-3, num(cp.rs, 50));
    const ls = (Math.max(1, num(cp.q, 50_000)) * rsx) / omegaS;
    const xp = { rs: rsx, ls, cs: 1 / (omegaS * omegaS * ls), c0: Math.max(0, num(cp.c0, 5)) * 1e-12 };
    const gb = (phase: number) => 1 / rl + (parts.closedPhases.includes(phase) ? 1 / rx : 0) + NODE_SHUNT;
    // vb = (vs / rs - vC0 (1 / rs + G)) / (1 / rs + gb + G); the crystal's current a to b is gb vb.
    const vbOf = (phase: number, vs: number, vc0: number) => (vs / rs - vc0 * (1 / rs + NODE_SHUNT)) / (1 / rs + gb(phase) + NODE_SHUNT);
    const system = (phase: number) => {
      const den = 1 / rs + gb(phase) + NODE_SHUNT;
      const g = gb(phase);
      return {
        a: [
          [0, 1 / xp.cs, 0],
          [-1 / xp.ls, -xp.rs / xp.ls, 1 / xp.ls],
          [0, -1 / xp.c0, (-g * (1 / rs + NODE_SHUNT)) / den / xp.c0],
        ],
        b: [0, 0, g / rs / den / xp.c0],
      };
    };
    if (!(xp.c0 > 0)) throw new Error("fine reference: the crystal's reference is written for c0 > 0");
    const na = netOfPin(circuit, parts.magnetic, "a");
    const nb = netOfPin(circuit, parts.magnetic, "b");
    const nx = netOfPin(circuit, parts.shunt, "a");
    return checkedOutputs(samples, (h) => ltiFromRest(system, pulse, parts.edgesS, samples, h), 1e-8, (x, idx) => {
      const s = samples[idx]!;
      const vs = pulse.vs(s.simTime);
      const vb = vbOf(s.phaseIndex, vs, x[2]!);
      const va = vb + x[2]!;
      const closed = parts.closedPhases.includes(s.phaseIndex);
      const iSeries = (vs - va) / rs;
      return {
        netV: { [na]: va, [nb]: vb, [nx]: closed ? vb : 0 },
        elementI: { [parts.source]: -iSeries, [parts.series]: iSeries, [parts.magnetic]: gb(s.phaseIndex) * vb, [parts.load!]: vb / rl, [parts.shunt]: closed ? vb / rx : 0, [parts.switch]: closed ? vb / rx : 0 },
      };
    });
  };
}

/** A MOS switch skeleton's parts, by component id: an ideal gate source on the gate, a supply through a load resistor. */
export interface MosSwitchParts {
  readonly supply: string;
  readonly gate: string;
  readonly load: string;
  readonly mos: string;
  /** +1 nmos (source on the datum, the load from the supply to the drain), -1 pmos (source on the supply, the load from the drain to the datum). */
  readonly polarity: 1 | -1;
  /** The gate source's voltage in each phase (the phases' `set`s). */
  readonly gateByPhase: readonly number[];
}

/**
 * W3-T4 (R174): the MOS switch skeletons' reference. Every sample sits 1 ms or more after a phase edge, and the gate is an
 * ideal source, so the drain's only time constant is Rd Cgd (nanoseconds): each sample is the phase's DC point, solved by
 * Newton on the kernel's own law (level 1 with lambda, classic's three regions; the body diode, 1 A at its vf, past
 * 40 Vt its tangent, plus GMIN_D) with the 1e-12 S node shunt on the drain and the gate. No charge current is left at a
 * DC point; classic carries a settled gate-charge current there (14-166 W0, R177).
 */
export function mosSwitchReference(parts: MosSwitchParts): FineReferenceSpec["evaluate"] {
  return (circuit, samples) => {
    const comp = (id: string) => {
      const c = circuit.components.find((x) => x.id === id);
      if (!c) throw new Error(`fine reference: no component "${id}"`);
      return (c.params ?? {}) as Record<string, unknown>;
    };
    const m = comp(parts.mos);
    const [vto, k, lambda] = [num(m.vto, 0.7), num(m.k, 0.02), num(m.lambda, 0)];
    const vdd = num(comp(parts.supply).voltage, NaN);
    const rl = num(comp(parts.load).resistance, NaN);
    const vt = BOLTZMANN_OVER_Q * ((circuit.environment?.temperatureC ?? 25) + 273.15);
    const isBody = Math.exp(-num(m.bodyDiodeVf, 0.7) / vt);
    const body = (v: number) => {
      const c = Math.min(v, 40 * vt);
      const e = Math.exp(c / vt);
      return isBody * (e - 1) + ((isBody * e) / vt) * Math.max(0, v - 40 * vt) + GMIN * v;
    };
    const level1 = (vgs: number, vds: number) => {
      const vov = vgs - vto;
      if (vov <= 0) return 0;
      return vds < vov ? k * (2 * vov * vds - vds * vds) * (1 + lambda * vds) : k * vov * vov * (1 + lambda * vds);
    };
    const pol = parts.polarity;
    const vs = pol > 0 ? 0 : vdd;
    // The current into the drain from the channel and the body diode (the body diode from source to drain in the device's frame).
    const into = (vg: number, vd: number) => pol * level1(pol * (vg - vs), pol * (vd - vs)) + (pol > 0 ? -body(vs - vd) : body(vd - vs));
    // The drain node's KCL: the load's current in, the device's out, the shunt.
    const kcl = (vg: number, vd: number) => (pol > 0 ? (vdd - vd) / rl : -vd / rl) - NODE_SHUNT * vd - into(vg, vd);
    const point = (vg: number) => {
      let [lo, hi] = [Math.min(0, vdd) - 1, Math.max(0, vdd) + 1];
      // KCL falls monotonically in vd: bisect to the last bit.
      for (let it = 0; it < 200 && hi - lo > 1e-15 * Math.max(1, Math.abs(hi)); it++) {
        const mid = 0.5 * (lo + hi);
        if (kcl(vg, mid) > 0) lo = mid;
        else hi = mid;
      }
      return 0.5 * (lo + hi);
    };
    const built = buildCoreNodes(circuit);
    const netOf = (component: string, pin: string) => {
      const node = built.pinNode.get(corePinKey(component, pin));
      const net = node === undefined ? null : built.netIdOfNode[node];
      if (!net) throw new Error(`fine reference: ${component}.${pin} does not resolve to a net`);
      return net;
    };
    const rows = samples.map((s) => {
      const vg = parts.gateByPhase[s.phaseIndex];
      if (vg === undefined) throw new Error(`fine reference: no gate voltage for phase ${s.phaseIndex}`);
      const vd = point(vg);
      return { vg, vd, id: into(vg, vd), il: pol > 0 ? (vdd - vd) / rl : vd / rl };
    });
    const netV = new Map<string, number[]>([[netOf(parts.mos, "d"), rows.map((r) => r.vd)]]);
    const elementI = new Map<string, number[]>([
      [parts.load, rows.map((r) => r.il)],
      // The device's current as the core reports it: into the drain (negative for a conducting pmos).
      [parts.mos, rows.map((r) => r.id)],
      // A source's current as the samples read it: minus what it delivers out of its positive pin. The supply feeds the
      // load (nmos) or the device's source, the load plus the drain shunt (pmos); the gate source feeds the gate shunt.
      [parts.supply, rows.map((r) => -(pol > 0 ? r.il : r.il + NODE_SHUNT * r.vd))],
      [parts.gate, rows.map((r) => -NODE_SHUNT * r.vg)],
    ]);
    return { netV, elementI };
  };
}
