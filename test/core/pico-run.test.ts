/**
 * PICO2C-I (R-E, blocker 74): the Pico's RUN pin as a circuit node. A switch from RUN to ground holds the RP2040 in
 * reset while closed (both cores stopped, GP25 let go to its reset pull-down) and the program boots again at the
 * instant it opens.
 *
 * References: RP2040 datasheet (build of 17 December 2026) 1.4.2 Table 1 p.13 (RUN: "Reset when driven low, run when
 * driven high"), Table 640 p.590 (RUN: Digital In (FT), reset state Pull-Up), Table 646 p.591-592 (FT pads: VIL at
 * most 0.8 V and VIH at least 2 V at IOVDD 3.3 V, RPU 50-80 kohm). The firmware is a bare image (the same words as
 * core/src/mcu/rp2040/reset_tests.rs `LED_FLASH`, source reset_led_tests.s): GP25 an SIO output driven high, then a
 * spin, so it lights at every boot, which MicroPython's REPL-typed script does not.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { setMcuFirmware } from "../../src/sim/engine/mcu.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Part = SimCircuit["components"][number];
const PINS = ["3v3", "gnd", ...Array.from({ length: 23 }, (_, i) => `gp${i}`), "gp25", "gp26", "gp27", "gp28", "run"];
const LED_FLASH = [0x21054803, 0x48036001, 0x61414903, 0xe7fe6241, 0x400140cc, 0xd0000000, 0x02000000];
/** GP25 driving 1 kOhm to ground through the pin's ~50 Ohm (as test/core/pico-watchdog.test.ts). */
const LIT_V = (3.3 * 1000) / 1050;

/** One UF2 block (UF2 spec: magics, flags 0x2000 family present, RP2040 family 0xe48bff56) at the XIP base. */
function uf2(words: number[]): Uint8Array {
  const b = new Uint8Array(512);
  const v = new DataView(b.buffer);
  const head = [0x0a324655, 0x9e5d5157, 0x2000, 0x10000000, 256, 0, 1, 0xe48bff56];
  head.forEach((w, i) => v.setUint32(i * 4, w, true));
  words.forEach((w, i) => v.setUint32(32 + i * 4, w >>> 0, true));
  v.setUint32(508, 0x0ab16f30, true);
  return b;
}

function circuit(): SimCircuit {
  return {
    components: [
      { id: "U1", kind: "raspberry_pi_pico", pins: PINS.map((id) => ({ id })), params: { vcc: 3.3, usb_power: 1 } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      { id: "RL", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } } as Part,
      { id: "S1", kind: "switch", pins: [{ id: "a" }, { id: "b" }], params: { closed: 0 } } as Part,
    ],
    wires: [
      { from_component: "U1", from_pin: "gnd", to_component: "G", to_pin: "gnd" },
      { from_component: "U1", from_pin: "gp25", to_component: "RL", to_pin: "a" },
      { from_component: "RL", from_pin: "b", to_component: "G", to_pin: "gnd" },
      { from_component: "U1", from_pin: "run", to_component: "S1", to_pin: "a" },
      { from_component: "S1", from_pin: "b", to_component: "G", to_pin: "gnd" },
    ],
  } as SimCircuit;
}

/** The usual reset circuit: `R_RC` from 3V3 to RUN, `C_RC` from RUN to ground, the button S1 across the capacitor. */
const R_RC = 10e3;
const C_RC = 1e-6;
function rcCircuit(): SimCircuit {
  const c = circuit();
  c.components.push(
    { id: "RR", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: R_RC } } as Part,
    { id: "CR", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: C_RC } } as Part,
  );
  c.wires.push(
    { from_component: "RR", from_pin: "a", to_component: "U1", to_pin: "3v3" },
    { from_component: "RR", from_pin: "b", to_component: "U1", to_pin: "run" },
    { from_component: "CR", from_pin: "a", to_component: "U1", to_pin: "run" },
    { from_component: "CR", from_pin: "b", to_component: "G", to_pin: "gnd" },
  );
  return c;
}

describe("PICO2C-I: the Pico's RUN pin", () => {
  beforeAll(async () => {
    await initCore();
    setMcuFirmware("raspberry_pi_pico", uf2(LED_FLASH));
  });

  it("a switch pulling RUN low stops GP25 and the program restarts it at release", () => {
    const core = new CoreEngine();
    core.load(circuit(), undefined, { stepS: 1e-4 });
    const v = (pin: string) => core.getNetV()[core.getNetIdForPin("U1", pin)!]!;
    core.advance(0.01);
    expect(core.lastConverged).toBe(true);
    expect(v("gp25")).toBeCloseTo(LIT_V, 2);
    // RUN open: its pull-up to 3V3 with nothing else on the net.
    expect(v("run")).toBeCloseTo(3.3, 3);
    expect(core.setParams([{ componentId: "S1", params: { closed: 1 } }])).toBe(true);
    core.advance(0.0101);
    expect(v("run")).toBeLessThan(0.8);
    // Held in reset: GP25 let go (its pad's reset pull-down into 1 kOhm: dark), and it stays so while RUN is low.
    expect(v("gp25")).toBeLessThan(0.1);
    core.advance(0.05);
    expect(core.lastConverged).toBe(true);
    expect(v("gp25")).toBeLessThan(0.1);
    expect(core.setParams([{ componentId: "S1", params: { closed: 0 } }])).toBe(true);
    // Released: the program boots from the release instant (a power-on boot takes 104 ns: reset_tests.rs) and
    // lights GP25 again within the next step.
    core.advance(0.0501);
    expect(v("run")).toBeCloseTo(3.3, 3);
    expect(v("gp25")).toBeCloseTo(LIT_V, 2);
    expect(Object.values(core.getWarnings())).toEqual([]);
  }, 120_000);

  it("an RC on RUN: the reset releases where RUN rises through VIH, at the closed-form instant, within one step", () => {
    // Closed form: once the button opens, RUN charges from V0 toward V = 3.3 V through R_RC in parallel with RUN's
    // own pull-up (65 kOhm, the middle of Table 646's RPU 50-80 kOhm), tau = (R_RC || 65k) C_RC, and crosses the
    // rising threshold VTH at t = tau ln((V - V0) / (V - VTH)) after the release. VTH = VIH = 2 V at IOVDD 3.3 V
    // (Table 646 p.591: the guaranteed level; the datasheet gives no typical). V0 is the closed button's divider:
    // the switch is 1 mOhm closed (core/src/solve/cc_truth_tests.rs SWITCH_G = 1e3 S) against R_RC || 65k.
    const V = 3.3;
    const VTH = 2.0;
    const STEP_S = 1e-5;
    const rth = (R_RC * 65e3) / (R_RC + 65e3);
    const tau = rth * C_RC;
    const v0 = (V * 1e-3) / (1e-3 + rth);
    // RUN starts at 0 V (C_RC uncharged) and rises through VIH once at power-on; by 0.1 s (11 tau) it is at V.
    const PRESS_S = 0.1;
    const RELEASE_S = 0.12;
    const cross = RELEASE_S + tau * Math.log((V - v0) / (V - VTH));
    const core = new CoreEngine();
    core.load(rcCircuit(), undefined, { stepS: STEP_S });
    const v = (pin: string) => core.getNetV()[core.getNetIdForPin("U1", pin)!]!;
    core.advance(PRESS_S);
    expect(core.lastConverged).toBe(true);
    expect(v("run")).toBeCloseTo(V, 3);
    expect(v("gp25")).toBeCloseTo(LIT_V, 2);
    expect(core.setParams([{ componentId: "S1", params: { closed: 1 } }])).toBe(true);
    core.advance(PRESS_S + 1e-4);
    expect(v("run")).toBeLessThan(1e-5);
    expect(v("gp25")).toBeLessThan(0.1);
    core.advance(RELEASE_S);
    expect(core.setParams([{ componentId: "S1", params: { closed: 0 } }])).toBe(true);
    core.advance(cross - STEP_S);
    expect(v("run"), "still under VTH").toBeLessThan(VTH);
    expect(v("gp25"), "one step before the crossing: still held").toBeLessThan(0.1);
    core.advance(cross + STEP_S);
    expect(v("run"), "past VTH").toBeGreaterThan(VTH);
    expect(v("gp25"), "one step after the crossing: released and booted").toBeCloseTo(LIT_V, 2);
    expect(core.lastConverged).toBe(true);
    expect(Object.values(core.getWarnings())).toEqual([]);
  }, 120_000);
});
