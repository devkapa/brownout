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
    if (!values || k === undefined || typeof m.coreValue !== "number" || typeof m.classicValue !== "number") {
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
