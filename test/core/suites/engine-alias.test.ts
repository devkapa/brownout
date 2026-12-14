/**
 * P0-IC: the core-suites resolver's decision (engine-alias.ts) and the core
 * stand-in for test/helpers/avr-running-engine.ts. Before P0-IC the plugin
 * mapped only sim-engine.js, so a suite file's `avrRunningEngine()` built a
 * classic engine and its "portable" cases passed on classic.
 */
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { SimEngine, type SimCircuit } from "./adapter.js";
import { avrRunningEngine, CoreSuiteNoStartUpSkipError } from "./avr-running-engine.js";
import {
  ADAPTER,
  aliasTarget,
  AVR_RUNNING_ENGINE,
  AVR_RUNNING_ENGINE_ON_CLASSIC,
  CORE_AVR_RUNNING_ENGINE,
  SIM_ENGINE,
} from "./engine-alias.js";
import { readClassification } from "./classification-totals.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..", "..");
const SUITE_FILES = readClassification().suites.map((suite) => suite.file);
const importsHelper = (file: string) => /from "(\.\.\/)+helpers\/avr-running-engine\.js"/.test(readFileSync(path.join(ROOT, file), "utf8"));

describe("engine-alias: which module answers a suite file's import", () => {
  it("sends classic SimEngine to the adapter, from any suite file", () => {
    expect(aliasTarget("test/sim/engine/hc595-qh2-daisy-chain.test.ts", SIM_ENGINE)).toBe(ADAPTER);
    expect(aliasTarget("test/sim/engine/arduino-bus.test.ts", SIM_ENGINE)).toBe(ADAPTER);
  });

  it("sends avrRunningEngine's helper to the core stand-in, so its cases run on the core", () => {
    expect(aliasTarget("test/sim/engine/hc595-qh2-daisy-chain.test.ts", AVR_RUNNING_ENGINE)).toBe(CORE_AVR_RUNNING_ENGINE);
    const redirected = SUITE_FILES.filter(importsHelper).filter((file) => !AVR_RUNNING_ENGINE_ON_CLASSIC.has(file));
    expect(redirected).toContain("test/sim/engine/hc595-qh2-daisy-chain.test.ts");
    for (const file of redirected) expect(aliasTarget(file, AVR_RUNNING_ENGINE), file).toBe(CORE_AVR_RUNNING_ENGINE);
  });

  it("leaves every other module alone", () => {
    expect(aliasTarget("test/sim/engine/hc595-qh2-daisy-chain.test.ts", "src/sim/engine/ac-analysis.ts")).toBeNull();
    expect(aliasTarget("test/sim/engine/hc595-qh2-daisy-chain.test.ts", "test/helpers/catalog.ts")).toBeNull();
  });

  it("names in its known hole only suite files that still import the helper", () => {
    // The hole's files keep classic (reported): a file that stops importing the helper, or leaves the suites, must
    // leave the list, so the list never outlives the hole.
    for (const file of AVR_RUNNING_ENGINE_ON_CLASSIC) {
      expect(SUITE_FILES, file).toContain(file);
      expect(importsHelper(file), file).toBe(true);
      expect(aliasTarget(file, AVR_RUNNING_ENGINE), file).toBeNull();
    }
  });
});

describe("the core stand-in for avrRunningEngine()", () => {
  beforeAll(async () => {
    await initCore();
  });

  const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
  const HC595 = ["qb", "qc", "qd", "qe", "qf", "qg", "qh", "gnd", "qh2", "/srclr", "srclk", "rclk", "/oe", "ser", "qa", "vcc"];
  const chip = { id: "u1", kind: "74hc595", pins: HC595.map((id) => ({ id })), params: {} };

  it("is the core adapter for a circuit with no board", () => {
    const engine = avrRunningEngine();
    expect(engine).toBeInstanceOf(SimEngine);
    engine.load({
      components: [
        { id: "vcc", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } },
        chip,
        { id: "clk", kind: "pulse_source", pins: [{ id: "pos" }, { id: "neg" }], params: { v1: 0, v2: 5, tr: 1e-6, tf: 1e-6, td: 0.5e-3, pw: 0.5e-3, per: 1e-3 } },
      ],
      wires: [
        wire("vcc", "pos", "u1", "vcc"), wire("vcc", "neg", "u1", "gnd"), wire("vcc", "pos", "u1", "/srclr"),
        wire("vcc", "neg", "u1", "/oe"), wire("vcc", "pos", "u1", "ser"), wire("clk", "pos", "u1", "srclk"),
        wire("vcc", "neg", "u1", "rclk"), wire("clk", "neg", "vcc", "neg"),
      ],
    } as SimCircuit);
    while (engine.simTime < 3e-3) engine.step(0.25e-3);
    // Three SER-high clocks: the core's 595 register (getIcState is the core's, through the adapter).
    expect(engine.getIcState("u1")?.shift).toBe(0b111);
  });

  it("refuses a circuit with a board rather than run it with the start-up the case does not expect", () => {
    const engine = avrRunningEngine();
    const circuit = {
      components: [{ id: "uno", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((pin) => ({ id: pin.id })), params: { vcc: 5, usb_power: 1 } }, chip],
      wires: [wire("uno", "5v", "u1", "vcc"), wire("uno", "gnd", "u1", "gnd")],
    } as SimCircuit;
    expect(() => engine.load(circuit)).toThrow(CoreSuiteNoStartUpSkipError);
  });
});
