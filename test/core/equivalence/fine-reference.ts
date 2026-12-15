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
