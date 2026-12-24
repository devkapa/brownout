/**
 * W3-C4 item 2: classic's supply-gating chatter warning (`rail_ic_power_chatter`, SUPPLY_GATED_KINDS) for the lm393,
 * on both engines. An lm393 whose IN1- sits on its own rail and IN1+ on ground, OUT1 on the rail too, on a
 * {9 V, 20 mA} bench supply with 10 nF on the rail: the limit charges the rail to the chip's power-on level
 * (0.9 vcc_min = 1.8 V); there, powered, unit 1 sinks the rail through R_out = max(50, min(1000, vS / (4 io_max))) =
 * 50 ohm, 36 mA at 1.8 V, past the limit, and pulls it back under that level; unpowered, it releases and the rail
 * rises past it again. No state holds at any step size: classic stops at the hosts' floor and latches the warning,
 * naming the chip, with the level its supply is stuck at.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../src/host/headless.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";

beforeAll(async () => {
  await initCore();
});

type Component = SimCircuit["components"][number];

const LM393_PINS = ["1", "2", "3", "4", "5", "6", "7", "8"];
const POWER_ON = 0.9 * 2.0;

const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

/**
 * `psu`: the rail is a {9 V, 20 mA} bench supply's, in current limit at the edge. Otherwise a 9 V source feeds the rail
 * through 1 kohm (7.2 mA at 1.8 V, under the 36 mA sink): the same chatter with no current-limited supply, and a rail
 * the core holds in a stepped partition (with the bench supply, the hub's rail in exact mode: HUBREG, see below).
 */
function lm393OnStarvedRail(psu: boolean): SimCircuit {
  const components: Component[] = [
    { id: "gnd", kind: "ground", pins: [{ id: "gnd" }], params: {} },
    psu
      ? { id: "psu", kind: "bench_psu", catalogUid: "supply-var", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 9, iLimit: 0.02 } }
      : { id: "psu", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 9 } },
    { id: "crail", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 10e-9, esr: 0 } },
    { id: "cmp", kind: "lm393", pins: LM393_PINS.map((id) => ({ id })), params: {} },
  ];
  let rail: [string, string] = ["psu", "pos"];
  const wires = [wire("psu", "neg", "gnd", "gnd")];
  if (!psu) {
    components.push({ id: "rs", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } });
    wires.push(wire("psu", "pos", "rs", "a"));
    rail = ["rs", "b"];
  }
  wires.push(
    wire("crail", "a", rail[0], rail[1]),
    wire("crail", "b", "gnd", "gnd"),
    wire("cmp", "8", rail[0], rail[1]),
    wire("cmp", "4", "gnd", "gnd"),
    wire("cmp", "2", rail[0], rail[1]),
    wire("cmp", "3", "gnd", "gnd"),
    wire("cmp", "1", rail[0], rail[1]),
  );
  return { components, wires };
}

function expectChatter(runner: HeadlessRunner, railAt: [string, string], reachS: number, detail: string): void {
  const rail = runner.netIdFor(railAt[0], railAt[1])!;
  const result = runner.run({ durationS: 1e-3 });
  expect(result.hitMinStep).toBe(true);
  expect(runner.simTime).toBeGreaterThan(0.95 * reachS);
  expect(runner.simTime).toBeLessThan(1.05 * reachS);
  expect(Math.abs(runner.snapshot().netV[rail]! - POWER_ON)).toBeLessThan(0.1);
  const warnings = runner.engine.takeNewWarnings();
  expect(warnings.map((w) => [w.code, w.componentId])).toEqual([["rail_ic_power_chatter", "cmp"]]);
  expect(warnings[0]!.value).toBeCloseTo(POWER_ON, 9);
  expect(warnings[0]!.detail).toBe(detail);
}

describe("an lm393 that cannot power up on its own starved rail", () => {
  it("classic, bench supply in current limit: stops at its power-on level and latches rail_ic_power_chatter", () => {
    const runner = new HeadlessRunner({ engine: "classic" });
    runner.load(lm393OnStarvedRail(true));
    // By hand: 20 mA into 10 nF is 2e6 V/s, so the rail reaches 1.8 V 0.9 us after load.
    expectChatter(runner, ["psu", "pos"], 0.9e-6, "Supply stuck at 1.8 V (limit 20 mA)");
  });

  // HUBREG (ruling R182 (2)): a regime kernel on a hub rail loads; the hub is classified in exact mode and the rail's
  // stepped partition holds the chip's regime. Classic's reference holds to the power-on level (20 mA into 10 nF);
  // there the core runs on, the chip alternating across the level (within the floor step, 2 H_MIN at 2e6 V/s), and
  // latches classic's warning once, naming the supply's limit. (Before HUBREG it was declined at load.)
  it("core, bench supply: runs on at its power-on level and latches rail_ic_power_chatter with the limit once", () => {
    const runner = new HeadlessRunner({ engine: "core", coreSupportedKinds: CORE_IMPLEMENTED_KINDS });
    runner.load(lm393OnStarvedRail(true));
    expect([runner.activeEngine, runner.engineFallbackReasons]).toEqual(["core", []]);
    const rail = runner.netIdFor("psu", "pos")!;
    runner.run({ durationS: 0.8e-6 });
    expect(Math.abs(runner.snapshot().netV[rail]! - 1.6)).toBeLessThan(100e-6 + 1.6e-3);
    const result = runner.run({ durationS: 1e-3 - 0.8e-6 });
    expect(result.hitMinStep).toBe(false);
    expect(runner.simTime).toBeCloseTo(1e-3, 12);
    expect(Math.abs(runner.snapshot().netV[rail]! - POWER_ON)).toBeLessThan(0.1);
    const warnings = runner.readout.takeNewWarnings();
    expect(warnings.map((w) => [w.code, w.componentId])).toEqual([["rail_ic_power_chatter", "cmp"]]);
    expect(warnings[0]!.value).toBeCloseTo(POWER_ON, 9);
    expect(warnings[0]!.detail).toBe("Supply stuck at 1.8 V (limit 20 mA)");
    expect(warnings[0]!.since).toBeGreaterThan(0.9e-6 * (1 - 1e-3));
    expect(warnings[0]!.since).toBeLessThan(0.9e-6 * (1 + 1e-3) + 2e-8);
    runner.run({ durationS: 1e-4 });
    expect(runner.readout.takeNewWarnings()).toEqual([]);
  });

  // W3-C5: the 1 kohm board on both engines. Classic stops at the hosts' floor there; the core runs on, the chip
  // alternating at its power-on level as the regime's chatter (as a chip's power hold slides, ic-engine.test.ts), and
  // latches the same warning once, its `since` the power-up the alternation began at. (Before W3-C5 the core stopped at
  // the floor at the flip, reported at 1.27 us, with no warning: the kernel's per-iterate power gate.)
  const ON = -10e-6 * Math.log(0.8);
  it("classic, 1 kohm from 9 V: stops at its power-on level and latches rail_ic_power_chatter", () => {
    const runner = new HeadlessRunner({ engine: "classic", coreSupportedKinds: CORE_IMPLEMENTED_KINDS });
    runner.load(lm393OnStarvedRail(false));
    expect([runner.activeEngine, runner.engineFallbackReasons]).toEqual(["classic", []]);
    // By hand: the rail charges as 9 (1 - exp(-t / 10 us)), reaching 1.8 V at -10 us ln(0.8) = 2.231 us.
    expectChatter(runner, ["rs", "b"], ON, "Supply stuck at 1.8 V");
  });

  it("core, 1 kohm from 9 V: runs on at its power-on level and latches rail_ic_power_chatter once", () => {
    const runner = new HeadlessRunner({ engine: "core", coreSupportedKinds: CORE_IMPLEMENTED_KINDS });
    runner.load(lm393OnStarvedRail(false));
    expect([runner.activeEngine, runner.engineFallbackReasons]).toEqual(["core", []]);
    const rail = runner.netIdFor("rs", "b")!;
    const result = runner.run({ durationS: 1e-3 });
    expect(result.hitMinStep).toBe(false);
    expect(runner.simTime).toBeCloseTo(1e-3, 12);
    expect(Math.abs(runner.snapshot().netV[rail]! - POWER_ON)).toBeLessThan(0.1);
    const warnings = runner.readout.takeNewWarnings();
    expect(warnings.map((w) => [w.code, w.componentId])).toEqual([["rail_ic_power_chatter", "cmp"]]);
    expect(warnings[0]!.value).toBeCloseTo(POWER_ON, 9);
    expect(warnings[0]!.detail).toBe("Supply stuck at 1.8 V");
    expect(Math.abs(warnings[0]!.since - ON)).toBeLessThan(1e-3 * ON);
    runner.run({ durationS: 1e-4 });
    expect(runner.readout.takeNewWarnings()).toEqual([]);
  });
});
