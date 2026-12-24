/**
 * W3R5 item 2 (core/README.md, "Registered divergences, W3-R"; R174): a 7805
 * (`linear_reg`, vout 5, vdropout 2, iLimit 1) cold-starting into a bare
 * 100 uF from a 12 V `battery_pack` (rInternal 0.1) through a 0.1 ohm lead.
 * The fine reference is the physics, exact under backward Euler at any step
 * (the current is constant): the part charges the capacitor at its 1 A
 * limit, `v = t / C`, the input at 11.8 V, 5 V at 0.5 ms, then REG. The core
 * follows it from t = 0 (W3R4 item 1, W3R5 item 1). Classic latches the
 * output at 0 V with any input series resistance (ship-logs/w3r
 * probe-cold.mts) and is not changed: the second case pins that divergence,
 * so a classic fix shows up here.
 *
 * The core case runs on both compiles, exact (`noRailShortcut`) and default:
 * before W3R5 item 1 the exact one latched OFF at 0 V after a REG 5 V t = 0
 * and the default one failed its rail loop (ship-logs/w3r probe-cold-core.log).
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const part = (id: string, kind: string, pins: string[], params: Record<string, number>): Comp =>
  ({ id, kind, pins: pins.map((p) => ({ id: p })), params }) as Comp;

const C = 1e-4;
const circuit: SimCircuit = {
  components: [
    part("bat", "battery_pack", ["pos", "neg"], { voltage: 12, rInternal: 0.1 }),
    part("rl", "resistor", ["a", "b"], { resistance: 0.1 }),
    part("u", "linear_reg", ["in", "gnd", "out"], { vout: 5, vdropout: 2, iLimit: 1 }),
    part("c", "capacitor", ["a", "b"], { capacitance: C }),
  ],
  wires: [wire("bat", "pos", "rl", "a"), wire("rl", "b", "u", "in"), wire("bat", "neg", "u", "gnd"), wire("u", "out", "c", "a"), wire("c", "b", "bat", "neg")],
} as SimCircuit;

/** W0 on a voltage: 100 uV + 1e-3 relative. */
const w0v = (x: number): number => 1e-4 + 1e-3 * Math.abs(x);
/** The fine reference: the 1 A ramp to the 5 V setpoint. */
const truth = (t: number): number => Math.min(t / C, 5);
const H = 1e-5;
const STEPS = 100;

describe("W3R5: 7805 cold start through a series resistance (R174 divergence row)", () => {
  beforeAll(async () => {
    await initCore();
  });

  it.each([
    ["exact", { noRailShortcut: true }],
    ["default", undefined],
  ] as const)("the core (%s compile) charges at the 1 A limit from t = 0, then regulates (the fine reference within W0)", (_name, opts) => {
    const core = new CoreEngine();
    core.load(circuit, undefined, opts);
    const out = () => core.getNetV()[core.getNetIdForPin("u", "out")!]! - core.getNetV()[core.getNetIdForPin("bat", "neg")!]!;
    const vin = () => core.getNetV()[core.getNetIdForPin("u", "in")!]! - core.getNetV()[core.getNetIdForPin("bat", "neg")!]!;
    expect(Math.abs(out()), "t = 0: the capacitor's own 0 V").toBeLessThanOrEqual(w0v(0));
    expect(core.getIcState("u")?.reg, "t = 0: CC").toBe(2);
    for (let k = 1; k <= STEPS; k++) {
      const t = k * H;
      core.advance(t);
      const reg = core.getIcState("u")?.reg;
      if (t < 0.5e-3 - 1e-9) {
        expect(reg, `CC at ${t}`).toBe(2);
        expect(Math.abs(out() - truth(t)), `out at ${t}`).toBeLessThanOrEqual(w0v(truth(t)));
        expect(Math.abs(vin() - 11.8), `in at ${t}`).toBeLessThanOrEqual(1e-3);
        expect(Math.abs((core.getElementI().u ?? Number.NaN) + 1), `x at ${t}`).toBeLessThanOrEqual(1e-3);
      } else if (t > 0.55e-3) {
        expect(reg, `REG at ${t}`).toBe(0);
        expect(Math.abs(out() - 5), `out at ${t}`).toBeLessThanOrEqual(w0v(5));
      }
    }
    core.dispose();
  });

  it("classic holds the output at 0 V instead, outside W0 of the reference by ~980 W0 at 1 ms", () => {
    const e = new SimEngine();
    e.load(structuredClone(circuit));
    const out = () => e.getNetV()[e.getNetIdForPin("u", "out")!]! - e.getNetV()[e.getNetIdForPin("bat", "neg")!]!;
    let worst = 0;
    for (let k = 1; k <= STEPS; k++) {
      e.step(H);
      worst = Math.max(worst, Math.abs(out() - truth(k * H)) / w0v(truth(k * H)));
    }
    expect(Math.abs(out())).toBeLessThan(1e-6);
    expect(worst).toBeGreaterThan(900);
  });
});
