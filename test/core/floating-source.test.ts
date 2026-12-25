/**
 * FLOATSRC (blocker 57): circuits in the app's form whose board USB source
 * floats (no terminal reached from the datum through ideal sources), carried
 * by its branch unknown on the core (`devices::floating_source`).
 *
 * References (ship-logs/floatsrc1/DESIGN.md section 7): closed forms from the
 * board constants (compile/boards.ts: Rs = 0.27 + 0.15 ohm, R_idle = 5/0.045
 * ohm, E_usb = 5 V) and ngspice-47 (/opt/homebrew/bin/ngspice, the binary
 * exactr0 used; decks and outputs in ship-logs/floatsrc1/ngspice/s1, s2b,
 * s2p, s3a, s3b, 12 digits). Voltages to W0 (100 uV + 1e-3 |v|), currents
 * to 1 nA + 1e-3 |i|. Each reading at three host frame sizes: 1 ms frames,
 * 1/60 s frames and one whole run. Every test but T2 fell back to classic on
 * the base (`-3 floating`); T2 is a guard (it ran on the base).
 */
import { readFileSync } from "node:fs";
import { beforeAll, describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../src/host/headless.js";
import { initCore } from "../../src/core/wasm.js";
import { normalizeArduinoUnoPins } from "../../src/circuit/arduino.js";
import { setAvr8Module } from "../../src/sim/engine/arduino.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

beforeAll(async () => {
  await initCore();
  setAvr8Module(await import("avr8js"));
});

const RS = 0.27 + 0.15;
const R_IDLE = 5 / 0.045;
const E_TH = (5 * R_IDLE) / (R_IDLE + RS);
const R_TH = (R_IDLE * RS) / (R_IDLE + RS);

type Part = SimCircuit["components"][number];
const starter = JSON.parse(readFileSync(new URL("../fixtures/embedded/arduino-uno-pwm-rgb-led.sim.json", import.meta.url), "utf8"));
const uno: Part = { ...starter.components[0], pins: normalizeArduinoUnoPins(starter.components[0].pins), params: { ...starter.components[0].params, hex: "" } };
const res = (id: string, r: number): Part => ({ id, kind: "resistor", params: { resistance: r, tolerance: 0 }, pins: [{ id: "a" }, { id: "b" }] }) as Part;
const bat = (id = "bat1"): Part => ({ id, kind: "battery_pack", params: { voltage: 5 }, pins: [{ id: "pos" }, { id: "neg" }] }) as Part;
const w = (a: string, ap: string, b: string, bp: string) => ({ id: `${a}.${ap}-${b}.${bp}`, from_component: a, from_pin: ap, to_component: b, to_pin: bp, waypoints: [] });
const circuit = (components: Part[], wires: ReturnType<typeof w>[]): SimCircuit => ({ ...starter, components, wires }) as SimCircuit;

const SHAPES = {
  t1: circuit(starter.components.map((k: Part) => (k.kind === "arduino_uno" ? uno : k)), starter.wires),
  t2: circuit([uno, bat(), res("rl", 1000)], [w("bat1", "pos", "rl", "a"), w("rl", "b", "bat1", "neg")]),
  t2p: circuit(
    [bat(), res("rl", 1000), { id: "v2", kind: "voltage_source", params: { voltage: 3 }, pins: [{ id: "pos" }, { id: "neg" }] } as Part, uno, res("r1", 100), res("r2", 100)],
    [w("bat1", "pos", "rl", "a"), w("rl", "b", "bat1", "neg"), w("v2", "pos", "r1", "a"), w("r1", "b", "uno", "5v"), w("v2", "neg", "r2", "a"), w("r2", "b", "uno", "gnd")],
  ),
  t3a: circuit([uno, bat(), res("rj", 10000)], [w("bat1", "pos", "rj", "a"), w("rj", "b", "uno", "gnd")]),
  t3b: circuit([uno, bat(), res("rj", 10000), res("rl", 1000)], [w("bat1", "neg", "rj", "a"), w("rj", "b", "uno", "gnd"), w("bat1", "pos", "rl", "a"), w("rl", "b", "bat1", "neg")]),
};

const FRAMES: [string, number][] = [["1 ms", 1e-3], ["1/60 s", 1 / 60], ["whole", 0.05]];
const END = 0.05;

function run(c: SimCircuit, frame: number) {
  const r = new HeadlessRunner({ engine: "auto" });
  r.load(c);
  for (let t = 0; t < END - 1e-12; t += frame) r.run({ durationS: Math.min(frame, END - t) });
  const V = r.readout.getNetV();
  const I = r.readout.getElementI();
  return { r, v: (a: string, p: string) => V[r.netIdFor(a, p)!]!, i: (id: string) => I[id]! };
}

const w0v = (what: string, got: number, want: number) => expect(Math.abs(got - want), `${what}: got ${got}, want ${want}`).toBeLessThanOrEqual(100e-6 + 1e-3 * Math.abs(want));
const w0i = (what: string, got: number, want: number) => expect(Math.abs(got - want), `${what}: got ${got}, want ${want}`).toBeLessThanOrEqual(1e-9 + 1e-3 * Math.abs(want));

describe("floating board sources on the core (FLOATSRC, blocker 57)", () => {
  for (const [name, frame] of FRAMES) {
    it(`T1 the pwm-rgb starter as is runs on the core (${name} frames)`, () => {
      const { r, v, i } = run(SHAPES.t1, frame);
      expect(r.activeEngine, JSON.stringify(r.engineFallbackReasons)).toBe("core");
      // Closed form 5 Rs/(R_idle + Rs) = 18.82882703381 mV; ngspice s1 1.882882703381e-02.
      w0v("V(uno.gnd)", v("uno", "gnd"), (5 * RS) / (R_IDLE + RS));
      w0v("V(uno.gnd) vs ngspice s1", v("uno", "gnd"), 1.882882703381e-2);
      w0v("V(uno.5v)", v("uno", "5v"), 5);
      // -5/(R_idle + Rs) = -44.83054055670 mA; ngspice s1 i(vusb) -4.48305405567e-02.
      w0i("I(uno)", i("uno"), -5 / (R_IDLE + RS));
      w0i("I(uno) vs ngspice s1", i("uno"), -4.48305405567e-2);
      // The USB loop closes inside the board: the cell carries 0 (ngspice 2.0e-15).
      w0i("I(bat1)", i("bat1"), 0);
    });

    it(`T2 two islands: the board alone on USB, its own anchor (guard, ${name} frames)`, () => {
      const { r, v, i } = run(SHAPES.t2, frame);
      expect(r.activeEngine).toBe("core");
      // Anchor at uno.gnd: 0; ngspice s2b (1 S anchor) 1.8e-15; s2a: no DC solution (the island's level is undefined).
      w0v("V(uno.gnd)", v("uno", "gnd"), 0);
      w0v("V(uno.5v)", v("uno", "5v"), E_TH); // 4.981171172966, ngspice s2b 4.981171172966
      w0i("I(rl)", Math.abs(i("rl")), 5e-3); // ngspice s2b i(vbat) -5.00000000000e-03
    });

    it(`T2' the board's anchor lands on another source's return (${name} frames)`, () => {
      const { r, v, i } = run(SHAPES.t2p, frame);
      expect(r.activeEngine, JSON.stringify(r.engineFallbackReasons)).toBe("core");
      const loop = (3 - E_TH) / (200 + R_TH); // -9.885175170000 mA; ngspice s2p i(v2) 9.885175170000e-03
      w0v("V(uno.gnd)", v("uno", "gnd"), 100 * loop);
      w0v("V(uno.gnd) vs ngspice s2p", v("uno", "gnd"), -0.988517517);
      w0v("V(uno.5v)", v("uno", "5v"), 3 - 100 * loop); // ngspice 3.988517517000
      w0i("I(uno) vs ngspice s2p", i("uno"), -5.4678490476e-2);
    });

    it(`T3a bat1.pos through 10k to uno.gnd (${name} frames)`, () => {
      const { r, v } = run(SHAPES.t3a, frame);
      expect(r.activeEngine, JSON.stringify(r.engineFallbackReasons)).toBe("core");
      w0v("V(uno.gnd)", v("uno", "gnd"), 5); // ngspice s3a 5.000000000027
      w0v("V(uno.5v)", v("uno", "5v"), 5 + E_TH); // ngspice 9.981171172993
    });

    it(`T3b bat1.neg through 10k to uno.gnd (${name} frames)`, () => {
      const { r, v } = run(SHAPES.t3b, frame);
      expect(r.activeEngine, JSON.stringify(r.engineFallbackReasons)).toBe("core");
      w0v("V(uno.gnd)", v("uno", "gnd"), 0); // ngspice s3b 1.3e-11
      w0v("V(uno.5v)", v("uno", "5v"), E_TH); // ngspice 4.981171172980
    });
  }

  it("anchor stability: an unrelated island added before or after leaves every reading bit-identical", () => {
    // FLOATSRC3 item 4: T2' (anchored islands: the cell's, and v2's return) with a third island, a second
    // cell and 470 ohm, listed first and listed last. The anchor rule (core/README.md, Section anchor
    // record) is per island, so neither the anchors nor any reading of the original nets moves.
    const extra = [bat("bat9"), res("r9", 470)];
    const extraWires = [w("bat9", "pos", "r9", "a"), w("r9", "b", "bat9", "neg")];
    const base = run(SHAPES.t2p, 1 / 60);
    for (const [where, c] of [
      ["first", circuit([...extra, ...SHAPES.t2p.components], [...extraWires, ...SHAPES.t2p.wires])],
      ["last", circuit([...SHAPES.t2p.components, ...extra], [...SHAPES.t2p.wires, ...extraWires])],
    ] as const) {
      const got = run(c, 1 / 60);
      expect(got.r.activeEngine, where).toBe("core");
      for (const [a, p] of [["bat1", "pos"], ["bat1", "neg"], ["v2", "pos"], ["v2", "neg"], ["uno", "5v"], ["uno", "gnd"]] as const) {
        expect(Object.is(got.v(a, p), base.v(a, p)), `${where}: V(${a}.${p}) ${got.v(a, p)} vs ${base.v(a, p)}`).toBe(true);
      }
      for (const id of ["bat1", "rl", "v2", "uno", "r1", "r2"]) {
        expect(Object.is(got.i(id), base.i(id)), `${where}: I(${id}) ${got.i(id)} vs ${base.i(id)}`).toBe(true);
      }
    }
  });
});
