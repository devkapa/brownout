/**
 * N1V-K: kernels on a sliding supply. Before N1V-K the core declined any kernel in a partition holding a pin of a
 * chip whose supply node is free or moving (KERNEL_DECLINE_SLIDING); the two-state view now carries kernels (their
 * stamps in both states, their currents blended at the duty, their regime committed from the blended solution).
 * Two boards, each run on classic and on the core at classic's step, every net and element current judged in W0
 * (R172: 100 uV + 1e-3 |v|; 1 nA + 1e-3 |i|):
 * A. an lm393 on a 9 V battery (1 ohm internal resistance), IN- on a divider of the rail, IN+ on an RC from the rail;
 *    OUT1 sinks a 100 ohm load (90 mA, the rail sags 90 mV and IN- with it) until IN+ crosses, then releases; a
 *    cd4017 on the same rail counts OUT1 (its supply is free: the partition was declined SLIDING).
 * B. a tl431 2.5 V shunt regulator (100 ohm from the rail, REF on the cathode) on a bench PSU limited to 30 mA,
 *    with a 1 k load and a 74LS04 on the rail reading the cathode: the limit holds the rail at the chip's 4.75 V
 *    edge, where the chip slides (classic chatters), and the tl431's partition is solved in the two states.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { BUNDLED_DEFAULT_PARTS } from "../../src/parts/part-library.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type SimComponent = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];
type Frame = { netV: Record<string, number>; elementI: Record<string, number> };

beforeAll(async () => {
  await initCore();
});

const w = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const two = (id: string, kind: string, pins: [string, string], params: Record<string, number>): SimComponent => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const part = (id: string, kind: string): SimComponent => {
  const def = BUNDLED_DEFAULT_PARTS.find((p) => p.kind === kind)!;
  return { id, kind, catalogUid: def.uid, pins: def.pin_layout.map((p) => ({ id: p.id })), params: {} };
};

export function lm393OnBattery(): SimCircuit {
  const components: SimComponent[] = [
    { id: "gnd", kind: "ground", pins: [{ id: "gnd" }], params: {} },
    two("vbat", "voltage_source", ["pos", "neg"], { voltage: 9 }),
    two("rint", "resistor", ["a", "b"], { resistance: 1 }),
    two("rd1", "resistor", ["a", "b"], { resistance: 10_000 }),
    two("rd2", "resistor", ["a", "b"], { resistance: 10_000 }),
    two("rch", "resistor", ["a", "b"], { resistance: 1000 }),
    two("c1", "capacitor", ["a", "b"], { capacitance: 1e-6 }),
    two("rload", "resistor", ["a", "b"], { resistance: 100 }),
    part("u1", "lm393"),
    part("u2", "cd4017"),
  ];
  const wires: Wire[] = [
    w("vbat", "neg", "gnd", "gnd"),
    w("vbat", "pos", "rint", "a"),
    w("rint", "b", "u1", "8"),
    w("u1", "4", "gnd", "gnd"),
    w("rint", "b", "rd1", "a"),
    w("rd1", "b", "u1", "2"),
    w("rd2", "a", "u1", "2"),
    w("rd2", "b", "gnd", "gnd"),
    w("rint", "b", "rch", "a"),
    w("rch", "b", "u1", "3"),
    w("c1", "a", "u1", "3"),
    w("c1", "b", "gnd", "gnd"),
    w("rint", "b", "rload", "a"),
    w("rload", "b", "u1", "1"),
    w("u2", "vcc", "rint", "b"),
    w("u2", "gnd", "gnd", "gnd"),
    w("u2", "clk", "u1", "1"),
    w("u2", "clkinh", "gnd", "gnd"),
    w("u2", "reset", "gnd", "gnd"),
  ];
  return { components, wires };
}

/** Board B; `rail` replaces the PSU by an ideal source at that voltage (the reference's two states). */
export function tl431OnLimitedPsu(rail?: number): SimCircuit {
  const components: SimComponent[] = [
    { id: "gnd", kind: "ground", pins: [{ id: "gnd" }], params: {} },
    rail === undefined ? two("psu", "bench_psu", ["pos", "neg"], { voltage: 5, iLimit: 0.0227 }) : two("psu", "voltage_source", ["pos", "neg"], { voltage: rail }),
    two("rs", "resistor", ["a", "b"], { resistance: 100 }),
    two("rl", "resistor", ["a", "b"], { resistance: 1000 }),
    two("rk", "resistor", ["a", "b"], { resistance: 330 }),
    part("u1", "tl431"),
    part("u2", "74ls04"),
  ];
  const wires: Wire[] = [
    w("psu", "neg", "gnd", "gnd"),
    w("psu", "pos", "rs", "a"),
    w("rs", "b", "u1", "cathode"),
    w("u1", "ref", "u1", "cathode"),
    w("u1", "anode", "gnd", "gnd"),
    w("psu", "pos", "rl", "a"),
    w("rl", "b", "gnd", "gnd"),
    w("u2", "vcc", "psu", "pos"),
    w("u2", "gnd", "gnd", "gnd"),
    w("u2", "1a", "gnd", "gnd"),
    w("u2", "1y", "rk", "a"),
    w("rk", "b", "u1", "cathode"),
  ];
  return { components, wires };
}

function runBoth(circuit: SimCircuit, h: number, steps: number): { classic: Frame[]; core: Frame[]; engine: CoreEngine } {
  const classic = new SimEngine();
  classic.load(circuit);
  const core = new CoreEngine();
  core.load(circuit);
  const out = { classic: [] as Frame[], core: [] as Frame[], engine: core };
  for (let i = 1; i <= steps; i++) {
    classic.step(h);
    core.advance(i * h);
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() } });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() } });
  }
  return out;
}

const w0V = (got: number, want: number) => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number) => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

/** Classic at `h / sub`, sampled at each `h` (R174's fine reference). */
function classicFine(circuit: SimCircuit, h: number, steps: number, sub: number): Frame[] {
  const e = new SimEngine();
  e.load(circuit);
  const out: Frame[] = [];
  for (let i = 1; i <= steps; i++) {
    for (let k = 0; k < sub; k++) e.step(h / sub);
    out.push({ netV: { ...e.getNetV() }, elementI: { ...e.getElementI() } });
  }
  return out;
}

type Judged = { worstClassic: number; worstFine: number; explained: number; lagged: number; off: string[] };

/**
 * Every net and element current at every frame: within W0 of classic, or (R174) within W0 of the fine reference
 * with classic farther from it than the core. A net in `lagNets` (a counter's outputs) may instead match classic
 * one or two frames on: classic's comparator commits a step after the crossing (Q-W3-52, the core flips at the
 * located crossing, the fine reference's frame) and its counter takes the edge a step after that, where the core
 * applies the counter's delay within the step. `off` lists the samples that are none of these.
 */
function judge(core: Frame[], classic: Frame[], fine: Frame[], lagNets: Set<string>): Judged {
  const r: Judged = { worstClassic: 0, worstFine: 0, explained: 0, lagged: 0, off: [] };
  for (let k = 0; k < core.length; k++) {
    for (const cat of ["netV", "elementI"] as const) {
      const w0 = cat === "netV" ? w0V : w0I;
      for (const [id, want] of Object.entries(classic[k]![cat])) {
        const got = core[k]![cat][id] ?? NaN;
        const ref = fine[k]![cat][id]!;
        const toClassic = w0(got, want);
        const toFine = w0(got, ref);
        r.worstClassic = Math.max(r.worstClassic, toClassic);
        r.worstFine = Math.max(r.worstFine, toFine);
        if (toClassic <= 1) continue;
        if (toFine <= 1 && w0(want, ref) > toFine) r.explained += 1;
        else if (cat === "netV" && lagNets.has(id) && [1, 2].some((j) => k + j < classic.length && w0(got, classic[k + j]!.netV[id]!) <= 1)) r.lagged += 1;
        else r.off.push(`${cat} ${id} @${k}: core ${got} classic ${want} fine ${ref}`);
      }
    }
  }
  return r;
}

describe("N1V-K: kernels beside a chip whose supply moves load on the core", () => {
  it("A: an lm393 on a 9 V battery with internal resistance, its load sagging the rail, a cd4017 on the rail", () => {
    const h = 1e-5;
    const circuit = lm393OnBattery();
    const run = runBoth(circuit, h, 300);
    const net = (c: string, p: string) => run.engine.getNetIdForPin(c, p)!;
    const out = net("u1", "1");
    const rail = net("u1", "8");
    // OUT1 sinks first (IN- 4.48 V above IN+ 0 V; the lm393's own output resistance leaves 5.22 V under the
    // 100 ohm load), the rail sagged 47 mV; it releases when IN+ crosses (~0.7 ms) and the rail recovers.
    expect(run.core[10]!.netV[out]!).toBeLessThan(5.5);
    expect(run.core.at(-1)!.netV[out]!).toBeGreaterThan(8.99);
    expect(run.core[10]!.netV[rail]!).toBeLessThan(run.core.at(-1)!.netV[rail]! - 0.04);
    const counter = new Set(["q0", "q1", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "co"].map((p) => net("u2", p)));
    const j = judge(run.core, run.classic, classicFine(circuit, h, 300, 50), counter);
    console.log(`N1VK-A worst W0 to classic ${j.worstClassic.toFixed(3)}, to the fine reference ${j.worstFine.toFixed(3)}, R174-explained ${j.explained}, counter-lag ${j.lagged}, off ${j.off.length}: ${j.off.slice(0, 4).join("; ")}`);
    // Every other sample classic disagrees on is R174's: the core within W0 of the fine reference, classic
    // farther (the RC on IN+, and the frame of the crossing).
    expect(j.lagged).toBeLessThanOrEqual(4);
    expect(j.off).toEqual([]);
  });

  it("B: a tl431 shunt regulator on a 22.7 mA-limited PSU, a 74LS04 sliding at its edge beside it, against its two states", () => {
    const h = 1e-5;
    const run = runBoth(tl431OnLimitedPsu(), h, 100);
    const rail = run.engine.getNetIdForPin("u2", "vcc")!;
    // The reference (R103 (b), Filippov): classic's own laws in the chip's two states, the rail an ideal source
    // 0.1 mV either side of the chip's edge (0.9 x 4.75 V), weighted by the duty that meets the PSU's limit.
    const state = (v: number): Frame => {
      const e = new SimEngine();
      e.load(tl431OnLimitedPsu(v));
      for (let i = 0; i < 5; i++) e.step(h);
      return { netV: { ...e.getNetV() }, elementI: { ...e.getElementI() } };
    };
    const [on, off] = [state(4.2751), state(4.2749)];
    const wd = (0.0227 + off.elementI.psu!) / (off.elementI.psu! - on.elementI.psu!);
    expect(wd).toBeGreaterThan(0.1);
    expect(wd).toBeLessThan(0.9);
    const mix = (a: Record<string, number>, b: Record<string, number>) => Object.fromEntries(Object.keys(a).map((k) => [k, wd * a[k]! + (1 - wd) * b[k]!]));
    const ref: Frame = { netV: { ...mix(on.netV, off.netV), [rail]: 0.9 * 4.75 }, elementI: { ...mix(on.elementI, off.elementI), psu: -0.0227 } };
    // The tl431 in the two states: 21.16 mA powered (the chip's output feeds its cathode through 330 ohm),
    // 17.43 mA unpowered.
    expect(on.elementI.u1! - off.elementI.u1!).toBeGreaterThan(3e-3);
    let worst = 0;
    let where = "";
    for (let k = 0; k < run.core.length; k++) {
      for (const cat of ["netV", "elementI"] as const) {
        const w0 = cat === "netV" ? w0V : w0I;
        for (const [id, want] of Object.entries(ref[cat])) {
          const r = w0(run.core[k]![cat][id] ?? NaN, want);
          if (!(r <= worst)) [worst, where] = [r, `${cat} ${id} @${k}: core ${run.core[k]![cat][id]} reference ${want}`];
        }
      }
    }
    // Classic does not slide: it holds the starved chip off (sim-engine.ts `_heldPower`), the rail 4.37 V. The
    // core's slide is ruled (R92, R103 (b)); the comparison is with the reference.
    const c = run.classic.at(-1)!;
    console.log(`N1VK-B duty ${wd.toFixed(4)}; core vs two-state reference worst W0 ${worst.toFixed(4)} (${where}); classic rail ${c.netV[rail]} I(u1) ${c.elementI.u1}`);
    expect(worst, where).toBeLessThanOrEqual(1);
  });
});
