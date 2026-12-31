import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { getPartLibrary, resetPartLibrary, setPartLibrary } from "../../src/parts/part-library.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

/**
 * core/README.md, LEDs point 18: an LED's series resistance, in both engines.
 *
 * The expected currents are datasheet points, moved to the catalog's own Vf at
 * 20 mA (a part's Vf varies by far more from piece to piece than its slope):
 * the rise from 20 mA to the second current is the sheet's.
 * - AlGaAs red, Broadcom HDSP-4603: 1.8 V at 20 mA, 2.0 V at 100 mA (table).
 * - Yellow-green, Jiuzhou JZD050105G fig. 1: 2.00 V, 2.54 V at 100 mA.
 * - AlInGaP amber, Broadcom HSMA-A4xx fig. 3: 2.08 V, 2.285 V at 60 mA.
 * - InGaN blue, Avago ASMB-MTB0 fig. 2: 3.13 V, 3.955 V at 100 mA.
 * - Red 7-segment, Broadcom 5082-761x fig. 10: 2.10 V, 3.48 V at 90 mA.
 */
type SimComponent = SimCircuit["components"][number];

const part = (
  id: string, kind: string, pins: string[], params: Record<string, number | string> = {},
): SimComponent => ({ id, kind, pins: pins.map((pin) => ({ id: pin })), params });

/** Wires every listed net as a chain. */
function circuit(components: SimComponent[], nets: string[][]): SimCircuit {
  return {
    components: [...components, part("gnd", "ground", ["gnd"])],
    wires: nets.flatMap((net) => net.slice(1).map((pin, i) => {
      const [a, b] = [net[i]!.split("."), pin.split(".")];
      return { from_component: a[0]!, from_pin: a[1]!, to_component: b[0]!, to_pin: b[1]! };
    })),
    environment: { temperatureC: 25, lux: 100 },
  };
}

/** A source of `volts` straight across `load`'s two pins. */
const across = (volts: number, load: SimComponent, anode: string, cathode: string): SimCircuit =>
  circuit([part("vs", "voltage_source", ["pos", "neg"], { voltage: volts }), load], [
    ["vs.pos", `${load.id}.${anode}`],
    ["vs.neg", `${load.id}.${cathode}`, "gnd.gnd"],
  ]);

const led = (color: string, vf: number, extra: Record<string, number> = {}) =>
  part("d", "led", ["a", "k"], { color, vf, ...extra });
const SEG7_PINS = ["a", "b", "c", "d", "e", "f", "g", "dp", "com", "com2"];

interface Reading { element: number; channels: number[] | undefined; failures: number }

/** `before`, when given, runs first for 1 ms: a capacitor keeps its charge across the edit. */
const engines: Record<string, (c: SimCircuit, seconds: number, before?: SimCircuit) => Reading> = {
  classic(c, seconds, before) {
    const engine = new SimEngine();
    if (before) {
      engine.load(before);
      for (let k = 0; k < 1000; k++) engine.step(1e-6);
    }
    engine.load(c);
    for (let k = 0; k < Math.max(1, Math.round(seconds / 1e-6)); k++) engine.step(1e-6);
    return {
      element: engine.getElementI().d!,
      channels: engine.getElementChannelI().d,
      failures: Object.keys(engine.getFailures()).length,
    };
  },
  core(c, seconds, before) {
    const engine = new CoreEngine();
    if (before) {
      engine.load(before);
      engine.advance(1e-3);
    }
    engine.load(c);
    engine.advance((before ? 1e-3 : 0) + seconds);
    expect(engine.lastAdvanceFailure ?? null).toBeNull();
    const reading = {
      element: engine.getElementI().d!,
      channels: engine.getElementChannelI().d,
      failures: Object.keys(engine.getFailures()).length,
    };
    engine.dispose();
    return reading;
  },
};

describe.each(Object.keys(engines))("LED series resistance: %s", (name) => {
  const read = (c: SimCircuit, seconds = 5e-6, before?: SimCircuit) => engines[name]!(c, seconds, before);

  beforeAll(async () => {
    await initCore();
  });

  it.each([
    ["red", 1.8, 0.2, 0.1],
    ["green", 2, 0.54, 0.1],
    ["#ff8800", 2, 0.205, 0.06],
    ["blue", 3, 0.825, 0.1],
  ])("a %s LED passes its test current at Vf and the datasheet's current above it", (color, vf, rise, amps) => {
    expect(read(across(vf, led(color, vf), "a", "k")).element).toBeCloseTo(0.02, 9);
    const above = read(across(vf + rise, led(color, vf), "a", "k")).element;
    expect(above / amps).toBeGreaterThan(0.88);
    expect(above / amps).toBeLessThan(1.12);
  });

  it("a red 7-segment's segments follow their datasheet", () => {
    const lit = (volts: number) => read(across(volts, part("d", "seg7_cc", SEG7_PINS), "a", "com"));
    expect(lit(2).channels![0]).toBeCloseTo(0.02, 9);
    expect(lit(3.38).channels![0]! / 0.09).toBeGreaterThan(0.88);
    expect(lit(3.38).channels![0]! / 0.09).toBeLessThan(1.12);
    expect(lit(3.38).element).toBeCloseTo(lit(3.38).channels![0]!, 12);
  });

  it("each colour of an RGB and a bicolour LED has its own", () => {
    const rgb = (pin: string, volts: number) =>
      read(across(volts, part("d", "rgb_led", ["r_a", "g_a", "b_a", "com_k"]), pin, "com_k")).element;
    expect(rgb("r_a", 2) / 0.1).toBeCloseTo(1, 0);
    expect(rgb("g_a", 2.54) / 0.1).toBeCloseTo(1, 0);
    expect(rgb("b_a", 3.825) / 0.1).toBeCloseTo(1, 0);
    const bicolor = (pin: string, volts: number) =>
      read(across(volts, part("d", "bicolor_led", ["a1", "a2", "k"]), pin, "k")).element;
    expect(bicolor("a1", 2)).toBeCloseTo(rgb("r_a", 2), 9);
    expect(bicolor("a2", 2.54)).toBeCloseTo(rgb("g_a", 2.54), 9);
  });

  // The Inspector's swatches write `color` and `vf` and leave the part's uid.
  it("follows an LED's own colour and voltage, not the part it came as", () => {
    const amps = (color: string | undefined, vf: number, uid?: string) =>
      read(across(vf + 0.5, { ...part("d", "led", ["a", "k"], { ...(color ? { color } : {}), vf, iRated: 0.02 }), ...(uid ? { catalogUid: uid } : {}) }, "a", "k")).element;
    // To 1e-5: a named part warms by its own power within the run.
    const blue = amps("blue", 3, "led-blue");
    const red = amps("red", 1.8, "led-red");
    expect(red / blue).toBeGreaterThan(2);
    for (const [color, uid] of [["blue", "led-red"], ["blue", undefined], ["#4a6fff", undefined], [undefined, undefined]] as const) {
      expect(amps(color, 3, uid) / blue, `${color} ${uid}`).toBeCloseTo(1, 5);
    }
    expect(amps("red", 1.8, "led-blue") / red).toBeCloseTo(1, 5);
    // A piece a little off its part's typical voltage is still that part.
    expect(amps("red", 2.05, "led-red") / red).toBeCloseTo(1, 5);
    expect(amps("green", 2.2) / amps("green", 2, "led-green")).toBeCloseTo(1, 5);
    const bicolor = (params: Record<string, number | string>) =>
      read(across(3.5, { ...part("d", "bicolor_led", ["a1", "a2", "k"], params), catalogUid: "led-bicolor" }, "a1", "k")).element;
    expect(bicolor({ color1: "blue", vf1: 3 }) / blue).toBeCloseTo(1, 5);
  });

  it("knows a colour by any of its names, and a material through its voltage's spread", () => {
    // Each pair is one material written two ways. 0.3 V over Vf, where the resistance sets the current.
    const current = (color: string, vf: number, uid?: string): number =>
      read(across(vf + 0.3, { ...led(color, vf), ...(uid ? { catalogUid: uid } : {}) }, "a", "k")).element;
    for (const [uid, color, name, vf] of [
      ["led-amber", "#ff8800", "amber", 2], ["led-yellow", "#ffcc00", "yellow", 2.04],
      ["led-green", "green", "#4aff4a", 2.1], ["led-red", "red", "#ff4a4a", 2],
      [undefined, "green", "#22c55e", 2.1], [undefined, "#ff8800", "#f59e0b", 2],
    ] as const) {
      expect(current(name, vf, uid) / current(color, vf, uid), `${name} at ${vf} V`).toBeCloseTo(1, 5);
    }
    const bicolor = (vf2: number): number => read(across(vf2 + 0.3,
      part("d", "bicolor_led", ["a1", "a2", "k"], { color1: "#ff4a4a", color2: "#4aff4a", vf1: 1.8, vf2 }), "a2", "k")).element;
    expect(bicolor(2.1) / bicolor(1.9)).toBeCloseTo(1, 5);
  });

  it("takes a host's LED part that has no default params", () => {
    const { default_params: _, ...bare } = getPartLibrary().find((p) => p.uid === "led-blue")!;
    // Its own specs object: a part is known by that, and led-blue must not answer for it.
    const host = { ...bare, uid: "led-host", electrical_specs: { ...bare.electrical_specs } };
    setPartLibrary([...getPartLibrary(), host as unknown as ReturnType<typeof getPartLibrary>[number]]);
    try {
      const amps = (uid: string) => read(across(3.5, { ...led("blue", 3), catalogUid: uid }, "a", "k")).element;
      expect(amps("led-host") / amps("led-blue")).toBeCloseTo(1, 5);
    } finally {
      resetPartLibrary();
    }
  });

  it("an authored rs wins, 0 is none, and iRated re-rates the catalog's", () => {
    const at = (extra: Record<string, number>, volts = 2) =>
      read(across(volts, led("red", 1.8, extra), "a", "k")).element;
    const vtn = 2 * 8.617333262145e-5 * 298.15;
    const plain = 0.02 * Math.exp(0.2 / vtn);
    expect(at({ rs: 0 }) / plain).toBeCloseTo(1, 6);
    // V = Vf + vtn ln(I / 20 mA) + rs (I - 20 mA).
    const i = at({ rs: 5 });
    expect(1.8 + vtn * Math.log(i / 0.02) + 5 * (i - 0.02)).toBeCloseTo(2, 9);
    // A die of ten times the rating carries ten times the current everywhere.
    expect(at({ iRated: 0.2 }) / at({})).toBeCloseTo(10, 6);
  });

  /**
   * A bench supply's output capacitor, 470 uF behind 50 milliohm at 5 V, on a
   * bare red LED. The LED's own 1.6 ohm holds the peak at
   * (5 - 1.8 - vtn ln(I / 20 mA)) / 1.65 = 1.8 A; without it the peak is the
   * capacitor's resistance's alone, 40 A or more, and the LED burns out.
   */
  it("a red LED survives a bench supply's output capacitor", () => {
    const cap = part("c", "capacitor", ["a", "b"], { capacitance: 470e-6, esr: 0.05 });
    const charging = across(5, cap, "a", "b");
    const c = circuit([cap, led("red", 1.8)], [["c.a", "d.a"], ["c.b", "d.k", "gnd.gnd"]]);
    const start = read(c, 2e-6, charging).element;
    expect(start).toBeGreaterThan(1.6);
    expect(start).toBeLessThan(1.85);
    expect(read(c, 5e-3, charging).failures).toBe(0);
    const bare = circuit([cap, led("red", 1.8, { rs: 0 })], [["c.a", "d.a"], ["c.b", "d.k", "gnd.gnd"]]);
    expect(read(bare, 5e-3, charging).failures).toBe(1);
  });
});
