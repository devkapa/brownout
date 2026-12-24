/**
 * W3R6 item 2: a catalog 7805 (`reg-7805`: TO-220 profile, 23.9 C/W, tau
 * 15 s, trip 150 C, restart 135 C) from 12 V into a 0.83 A sink heats by
 * classic's SE:8213 drive (`(12 - 5) 0.83 + 12 Iq`, ~5.9 W toward ~166 C),
 * trips into thermal shutdown (OFF: the output at 0 V, 0 W), cools to the
 * restart, heats again and trips again. The core runs it (CORE_THERMAL_KINDS
 * takes the regulators; before, `unsupported-feature:thermal`) and agrees with
 * classic within W0's thermal share (R130: 1e-3 C + 1e-3 of the rise) away
 * from the flips, and on each flip instant within the time its temperature
 * takes to cross that tolerance at its rate there.
 *
 * Classic reads the flag one step late (Q-W3-69): at 10 ms steps it heats a
 * step past 150 C and restarts a step late at the Iq loss only, which leaves
 * it ~0.07 C cooler through the next heating and its second trip ~65 ms after
 * the core's (ship-logs/w3r probe-thermal-core.log); the core trips on the
 * closed form's crossing. So classic runs at 1 ms here, where that lag is
 * within the tolerance.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const part = (id: string, kind: string, pins: string[], params: Record<string, number>, catalogUid?: string): Comp =>
  ({ id, kind, catalogUid, pins: pins.map((p) => ({ id: p })), params }) as Comp;

const circuit: SimCircuit = {
  components: [
    part("vs", "voltage_source", ["pos", "neg"], { voltage: 12 }),
    part("u", "linear_reg", ["in", "gnd", "out"], { vout: 5, vdropout: 2, iLimit: 1 }, "reg-7805"),
    // A current sink, not a resistor: a 6 ohm resistor would burn out (classic's 0.25 W rating) in 80 ms.
    part("rl", "current_source", ["pos", "neg"], { current: 5 / 6 }),
  ],
  wires: [wire("vs", "pos", "u", "in"), wire("vs", "neg", "u", "gnd"), wire("u", "out", "rl", "pos"), wire("rl", "neg", "vs", "neg")],
} as SimCircuit;

/** Classic's step, and the sampling interval. */
const H = 1e-3;
const SAMPLE = 0.01;
const END = 46;
const W0T = (t: number): number => 1e-3 + 1e-3 * Math.abs(t - 25);

interface Sample {
  t: number;
  temp: number;
  down: boolean;
  out: number;
}

function runClassic(): Sample[] {
  const e = new SimEngine();
  e.load(structuredClone(circuit));
  const out: Sample[] = [];
  const steps = Math.round(END / H);
  const every = Math.round(SAMPLE / H);
  for (let k = 1; k <= steps; k++) {
    e.step(H);
    if (k % every !== 0) continue;
    const th = e.getThermalState("u")!;
    const v = e.getNetV()[e.getNetIdForPin("u", "out")!]! - e.getNetV()[e.getNetIdForPin("vs", "neg")!]!;
    out.push({ t: k * H, temp: th.temperatureC, down: th.thermalShutdown, out: v });
  }
  return out;
}

describe("W3R6: a catalog 7805's thermal record and shutdown against classic", () => {
  beforeAll(async () => {
    await initCore();
  });

  it("heats, trips OFF, restarts and trips again as classic does (W0's thermal share)", () => {
    const classic = runClassic();
    const core = new CoreEngine();
    core.load(circuit);
    expect(core.getThermalState("u"), "the core heats the regulator").toBeDefined();
    const flips = (s: Sample[]) => s.flatMap((x, k) => (k > 0 && x.down !== s[k - 1]!.down ? [x.t] : []));
    const coreSamples: Sample[] = [];
    for (const c of classic) {
      core.advance(c.t);
      const th = core.getThermalState("u")!;
      const v = core.getNetV()[core.getNetIdForPin("u", "out")!]! - core.getNetV()[core.getNetIdForPin("vs", "neg")!]!;
      coreSamples.push({ t: c.t, temp: th.temperatureC, down: th.thermalShutdown, out: v });
    }
    const cf = flips(classic);
    const kf = flips(coreSamples);
    expect(cf.length, `classic's flips ${cf}`).toBeGreaterThanOrEqual(3);
    expect(kf.length, `core ${kf} vs classic ${cf}`).toBe(cf.length);
    // Each flip within the time T takes to cross W0_T at its rate there (one
    // sample of classic's lag on top: it reads the flag a step late).
    for (let j = 0; j < cf.length; j++) {
      const k = classic.findIndex((s) => s.t === cf[j]);
      const rate = Math.abs(classic[k - 1]!.temp - classic[k - 2]!.temp) / SAMPLE;
      expect(Math.abs(kf[j]! - cf[j]!), `flip ${j}: core ${kf[j]} classic ${cf[j]}`).toBeLessThanOrEqual(W0T(classic[k]!.temp) / rate + SAMPLE);
    }
    let worst = 0;
    let at = "";
    for (let k = 0; k < classic.length; k++) {
      const c = classic[k]!;
      const x = coreSamples[k]!;
      if (cf.some((t) => Math.abs(t - c.t) <= 2 * SAMPLE) || kf.some((t) => Math.abs(t - c.t) <= 2 * SAMPLE)) continue;
      expect(x.down, `shutdown at ${c.t}`).toBe(c.down);
      const r = Math.abs(x.temp - c.temp) / W0T(c.temp);
      if (r > worst) [worst, at] = [r, `t ${c.t}: core ${x.temp} classic ${c.temp}`];
      expect(Math.abs(x.out - c.out), `out at ${c.t}`).toBeLessThanOrEqual(1e-4 + 1e-3 * Math.abs(c.out));
    }
    expect(worst, `T within W0's thermal share (worst ${at})`).toBeLessThanOrEqual(1);
    core.dispose();
  });
});
