/**
 * P0-IC: the core-suites resolver's decision (engine-alias.ts) and the core
 * stand-in for test/helpers/avr-running-engine.ts. Before P0-IC the plugin
 * mapped only sim-engine.js, so a suite file's `avrRunningEngine()` built a
 * classic engine and its "portable" cases passed on classic. AVRLEAD closed
 * the last 13 (the stand-in loads boards past their start-up on the core) and
 * guards the rule: no suite file reaches a classic engine through a helper.
 */
import { existsSync, readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../../src/core/wasm.js";
import { HeadlessRunner } from "../../../src/host/headless.js";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { SimEngine as ClassicSimEngine } from "../../../src/sim/engine/sim-engine.js";
import { avrRunningEngine as classicAvrRunningEngine } from "../../helpers/avr-running-engine.js";
import { SimEngine, type SimCircuit } from "./adapter.js";
import { avrRunningEngine } from "./avr-running-engine.js";
import { ADAPTER, aliasTarget, AVR_RUNNING_ENGINE, CORE_AVR_RUNNING_ENGINE, SIM_ENGINE } from "./engine-alias.js";
import { readClassification } from "./classification-totals.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..", "..");
const SUITE_FILES = readClassification().suites.map((suite) => suite.file);
const importsHelper = (file: string) => /from "(\.\.\/)+helpers\/avr-running-engine\.js"/.test(readFileSync(path.join(ROOT, file), "utf8"));

/** A module's relative VALUE imports (an `import type` brings no engine), as repository-relative .ts paths. */
function valueImports(file: string): string[] {
  const text = readFileSync(path.join(ROOT, file), "utf8");
  const out: string[] = [];
  for (const m of text.matchAll(/^import\s+(type\s+)?[^;]*?from\s+"(\.{1,2}\/[^"]+)"/gms)) {
    if (m[1]) continue;
    const rel = path.posix.normalize(path.posix.join(path.posix.dirname(file), m[2]!)).replace(/\.js$/, ".ts");
    if (existsSync(path.join(ROOT, rel))) out.push(rel);
  }
  return out;
}

/** Whether a test-tree module reaches classic SimEngine by value through test-tree modules (helpers), memoised. */
const reachesClassic = new Map<string, boolean>();
function helperReachesClassic(file: string, seen = new Set<string>()): boolean {
  const known = reachesClassic.get(file);
  if (known !== undefined) return known;
  if (seen.has(file)) return false;
  seen.add(file);
  const hit = valueImports(file).some((dep) => dep === SIM_ENGINE || (dep.startsWith("test/") && helperReachesClassic(dep, seen)));
  reachesClassic.set(file, hit);
  return hit;
}

describe("engine-alias: which module answers a suite file's import", () => {
  it("sends classic SimEngine to the adapter, from any suite file", () => {
    expect(aliasTarget("test/sim/engine/hc595-qh2-daisy-chain.test.ts", SIM_ENGINE)).toBe(ADAPTER);
    expect(aliasTarget("test/sim/engine/arduino-bus.test.ts", SIM_ENGINE)).toBe(ADAPTER);
  });

  it("sends avrRunningEngine's helper to the core stand-in from every suite file, so its cases run on the core", () => {
    const users = SUITE_FILES.filter(importsHelper);
    // P0-IC's daisy chain and AVRLEAD's 13 cases (the files P0-IC had left on classic).
    for (const file of [
      "test/sim/engine/hc595-qh2-daisy-chain.test.ts",
      "test/sim/engine/arduino-bus.test.ts",
      "test/sim/engine/mcu-display-replay.test.ts",
      "test/sim/engine/mcu-servo-replay.test.ts",
      "test/sim/engine/servo-engine-physics.test.ts",
      "test/sim/engine/ssd1306-engine.test.ts",
      "test/sim/engine/wave8-max7219.test.ts",
    ]) expect(users, file).toContain(file);
    for (const file of users) expect(aliasTarget(file, AVR_RUNNING_ENGINE), file).toBe(CORE_AVR_RUNNING_ENGINE);
  });

  it("lets no suite file reach a classic engine through a test helper (AVRLEAD guard)", () => {
    // The plugin rewrites only a suite file's OWN imports, so a helper that imports classic SimEngine by value
    // (directly or through another helper) would hand a suite case a classic engine. Each such helper a suite file
    // imports must itself be aliased at that import.
    const leaks: string[] = [];
    let helpersSeen = 0;
    for (const file of SUITE_FILES) {
      for (const dep of valueImports(file)) {
        if (!dep.startsWith("test/") || SUITE_FILES.includes(dep)) continue;
        helpersSeen++;
        if (helperReachesClassic(dep) && aliasTarget(file, dep) === null) leaks.push(`${file} -> ${dep}`);
      }
    }
    expect(helpersSeen).toBeGreaterThan(0);
    expect(helperReachesClassic(AVR_RUNNING_ENGINE)).toBe(true); // the walk sees the one helper that does
    expect(leaks).toEqual([]);
  });

  it("leaves every other module alone", () => {
    expect(aliasTarget("test/sim/engine/hc595-qh2-daisy-chain.test.ts", "src/sim/engine/ac-analysis.ts")).toBeNull();
    expect(aliasTarget("test/sim/engine/hc595-qh2-daisy-chain.test.ts", "test/helpers/catalog.ts")).toBeNull();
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

  it("loads a circuit with a board on the core, not on classic (the probe: the engine's class and its runner)", () => {
    const circuit = {
      components: [{ id: "uno", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((pin) => ({ id: pin.id })), params: { vcc: 5, usb_power: 1 } }, chip],
      wires: [wire("uno", "5v", "u1", "vcc"), wire("uno", "gnd", "u1", "gnd")],
    } as SimCircuit;
    // The classic helper is classic: the reason it must never answer a suite file's import.
    expect(classicAvrRunningEngine()).toBeInstanceOf(ClassicSimEngine);
    const engine = avrRunningEngine();
    expect(engine).toBeInstanceOf(SimEngine);
    expect(engine).not.toBeInstanceOf(ClassicSimEngine);
    engine.load(circuit);
    const runner = (engine as unknown as { _runner: { activeEngine: string } })._runner;
    expect(runner.activeEngine).toBe("core");
  });

  it("is a runner option only the core takes, so no fallback runs the boards on classic", () => {
    expect(() => new HeadlessRunner({ engine: "auto", avrRunning: true })).toThrow(/avrRunning needs engine "core"/);
    expect(() => new HeadlessRunner({ avrRunning: true })).toThrow(/avrRunning needs engine "core"/);
    expect(() => new HeadlessRunner({ engine: "core", avrRunning: true })).not.toThrow();
  });
});
