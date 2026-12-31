/**
 * What a chip draws from its own supply, beside what its output delivers, and
 * the one sign every output's current is reported in: positive while the part
 * delivers current out of the pin.
 *
 * Each board's supply `v` feeds the chip and nothing else, so what the chip
 * says it draws is held to the current the solver puts through that supply,
 * and to a hand figure from the part's own numbers.
 */

import { beforeAll, describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { buildPhysicsTelemetry } from "../../src/sim/physics-telemetry.js";
import type { ComponentPhysicsTelemetry } from "../../src/sim/messages.js";
import rawCatalog from "../helpers/catalog.js";

type SimComponent = SimCircuit["components"][number];
type Net = readonly string[];

/** A catalogued part, its own pins and default parameters. */
function chip(id: string, uid: string, params: Record<string, number | string> = {}): SimComponent {
  const found = rawCatalog.parts.find((candidate) => candidate.uid === uid)!;
  return {
    id,
    kind: found.kind,
    catalogUid: uid,
    pins: found.pin_layout!.map((pin) => ({ id: pin.id })),
    params: { ...(found.default_params as Record<string, number | string>), ...params },
  };
}
const source = (id: string, voltage: number): SimComponent => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } });
const resistor = (id: string, resistance: number): SimComponent => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } });

/** `nets` as lists of `part.pin`. */
function board(components: SimComponent[], ...nets: Net[]): SimCircuit {
  const wires = nets.flatMap((net) => net.slice(1).map((end) => {
    const [from_component, from_pin] = net[0]!.split(".") as [string, string];
    const [to_component, to_pin] = end.split(".") as [string, string];
    return { from_component, from_pin, to_component, to_pin };
  }));
  return { components, wires };
}

type Engine = "classic" | "core";
const ENGINES: Engine[] = ["classic", "core"];

/** The core declines an identified op-amp package (its self-heating is classic's); by kind alone it is the same law. */
const forCore = (circuit: SimCircuit): SimCircuit => ({
  ...circuit,
  components: circuit.components.map(({ catalogUid, ...rest }) => (["lm358", "mcp6002", "lm386"].includes(rest.kind) ? rest : { ...rest, catalogUid })),
});

function solve(which: Engine, given: SimCircuit, seconds = 5e-3): { parts: Record<string, ComponentPhysicsTelemetry>; elementI: Record<string, number> } {
  const circuit = which === "core" ? forCore(given) : given;
  if (which === "core") {
    const core = new CoreEngine();
    core.load(circuit);
    core.advance(seconds);
    return { parts: buildPhysicsTelemetry(core, circuit, true).components, elementI: { ...core.getElementI() } };
  }
  const classic = new SimEngine();
  classic.load(circuit);
  const h = 1e-5;
  for (let k = 0; k < Math.round(seconds / h); k++) classic.step(h);
  return { parts: buildPhysicsTelemetry(classic, circuit, true).components, elementI: { ...classic.getElementI() } };
}

const timer = (volts: number, high: boolean, load?: number): SimCircuit => board(
  [source("v", volts), chip("u", "ne555"), ...(load ? [resistor("load", load)] : [])],
  ["v.pos", "u.8", "u.4", ...(high ? [] : ["u.2", "u.6"])],
  ["v.neg", "u.1", ...(high ? ["u.2", "u.6"] : []), ...(load ? ["load.b"] : [])],
  ...(load ? [["u.3", "load.a"]] : []),
);

/** A follower at 2 V on 5 V, its load to `loadTo` volts from a source of its own. */
const follower = (uid: string, loadTo: number): SimCircuit => board(
  [source("v", 5), source("in", 2), source("far", loadTo), chip("u", uid), resistor("load", 1000)],
  ["v.pos", "u.8"],
  ["v.neg", "u.4", "in.neg", "far.neg", "u.5"],
  ["in.pos", "u.3"],
  ["u.1", "u.2", "load.a"],
  ["load.b", "far.pos"],
  ["u.6", "u.7"],
);

beforeAll(async () => {
  await initCore();
});

describe.each(ENGINES)("a chip's supply current and its output's sign (%s)", (which) => {
  function check(circuit: SimCircuit, want: { supply: number; output: number }, tolerance = 1e-6): void {
    const { parts, elementI } = solve(which, circuit);
    const { current, supplyCurrent } = parts.u!;
    expect(supplyCurrent).toMatchObject({ reference: "supply", direction: "positive-draw", aggregation: "single-path" });
    // The supply's branch is positive into its + pin, so a delivering one is negative.
    expect(Math.abs(supplyCurrent!.valueA + elementI.v!), `supply ${supplyCurrent!.valueA} against ${-elementI.v!}`).toBeLessThan(1e-9);
    expect(Math.abs(supplyCurrent!.valueA - want.supply), `supply ${supplyCurrent!.valueA} against ${want.supply}`).toBeLessThan(tolerance);
    expect(current!.direction).toBe("positive-delivered");
    expect(Math.abs(current!.valueA - want.output), `output ${current!.valueA} against ${want.output}`).toBeLessThan(tolerance);
  }

  // TI NE555 SLFS022I 7.4, typical, no load: 3 and 2 mA at 5 V, 10 and 9 mA at
  // 15 V. The classic engine leaves out CTL's divider, supply / 15 kohm.
  it.each([[5, false, 3e-3], [5, true, 2e-3], [15, false, 10e-3], [15, true, 9e-3]])("555 at %f V, OUT high %s, no load: the datasheet's draw and no output current", (volts, high, amps) => {
    check(timer(volts, high), { supply: amps - (which === "classic" ? volts / 15_000 : 0), output: 0 }, 1e-5);
  });

  it("555 into 1 kohm: the draw rises by what OUT delivers", () => {
    const { parts } = solve(which, timer(5, true, 1000));
    const idle = solve(which, timer(5, true)).parts.u!.supplyCurrent!.valueA;
    const delivered = parts.u!.current!.valueA;
    expect(delivered).toBeCloseTo(4.87e-3, 4);
    // Not exactly: OUT's own cross-current falls as the load pulls OUT down.
    expect(Math.abs(parts.u!.supplyCurrent!.valueA - idle - delivered)).toBeLessThan(0.02 * delivered);
    check(timer(5, true, 1000), { supply: parts.u!.supplyCurrent!.valueA, output: delivered });
  });

  it.each([["lm358", 0.7e-3], ["mcp6002", 0.2e-3]])("%s: a delivering output is positive and adds to the draw", (uid, quiescent) => {
    check(follower(uid, 0), { supply: quiescent + 2e-3, output: 2e-3 }, 1e-6);
  });

  it.each([["lm358", 0.7e-3], ["mcp6002", 0.2e-3]])("%s: a sinking output is negative and leaves the draw at its quiescent", (uid, quiescent) => {
    check(follower(uid, 5), { supply: quiescent, output: -3e-3 }, 1e-6);
  });

  it("LM386: rests at half its supply into its load", () => {
    const circuit = board(
      [source("v", 6), chip("u", "lm386"), resistor("load", 100)],
      ["v.pos", "u.6"],
      ["v.neg", "u.4", "u.2", "u.3", "load.b"],
      ["u.5", "load.a"],
    );
    check(circuit, { supply: 4e-3 + 3 / 102, output: 3 / 102 }, 1e-5);
  });

  it("7805: the input carries the load and the regulator's own current", () => {
    const circuit = board(
      [source("v", 9), chip("u", "reg-7805"), resistor("load", 100)],
      ["v.pos", "u.in"],
      ["v.neg", "u.gnd", "load.b"],
      ["u.out", "load.a"],
    );
    check(circuit, { supply: 0.05 + 0.0065, output: 0.05 });
  });

  it("LM317: the input carries the load and the adjustment current", () => {
    // 1.25 V across 125 ohm, and that 10 mA and the 50 uA through 375 ohm.
    const circuit = board(
      [source("v", 12), chip("u", "lm317"), resistor("r1", 125), resistor("r2", 375)],
      ["v.pos", "u.in"],
      ["v.neg", "r2.b"],
      ["u.out", "r1.a"],
      ["u.adj", "r1.b", "r2.a"],
    );
    check(circuit, { supply: 0.01 + 5e-5, output: 0.01 });
  });

  it("DC-DC buck: the input carries the output's power over its efficiency", () => {
    const circuit = board(
      [source("v", 12), chip("u", "dcdc-buck-5v"), resistor("load", 50)],
      ["v.pos", "u.in_pos"],
      ["v.neg", "u.in_neg", "u.out_neg", "load.b"],
      ["u.out_pos", "load.a"],
    );
    check(circuit, { supply: 0.5 / (0.85 * 12), output: 0.1 });
  });

  it("a 555 under its power-on level draws no more than CTL's divider, and says so", () => {
    expect(solve(which, timer(1, true)).parts.u!.supplyCurrent!.valueA).toBeCloseTo(which === "core" ? 1 / 15_000 : 0, 9);
  });

  it("LM393: its open collector only sinks, so its output current is negative", () => {
    // IN1- above IN1+: OUT1 pulls 5 V through 1 kohm down to its saturation.
    const circuit = board(
      [source("v", 5), source("in", 1), chip("u", "lm393"), resistor("pull", 1000)],
      ["v.pos", "u.8", "pull.a"],
      ["v.neg", "u.4", "in.neg", "u.3", "u.5", "u.6"],
      ["in.pos", "u.2"],
      ["u.1", "pull.b"],
    );
    const { parts, elementI } = solve(which, circuit);
    expect(parts.u!.current).toMatchObject({ reference: "output-unit-1", direction: "positive-delivered" });
    expect(elementI.pull).toBeGreaterThan(4e-3);
    expect(parts.u!.current!.valueA).toBeCloseTo(-elementI.pull!, 9);
    // Its own draw is not modelled: absent, rather than a wrong 0.
    expect(parts.u).not.toHaveProperty("supplyCurrent");
  });

  it("TL431: a shunt's current is its cathode's, not an output's", () => {
    const circuit = board(
      [source("v", 5), chip("u", "tl431"), resistor("r", 250)],
      ["v.pos", "r.a"],
      ["r.b", "u.ref", "u.cathode"],
      ["v.neg", "u.anode"],
    );
    const { parts } = solve(which, circuit);
    expect(parts.u!.current).toMatchObject({ reference: "cathode" });
    expect(parts.u!.current!.valueA).toBeGreaterThan(9e-3);
    expect(parts.u).not.toHaveProperty("supplyCurrent");
  });

  it("the engines' raw branch currents keep their own signs", () => {
    const circuit = board(
      [source("v", 9), chip("u", "reg-7805"), resistor("load", 100)],
      ["v.pos", "u.in"],
      ["v.neg", "u.gnd", "load.b"],
      ["u.out", "load.a"],
    );
    expect(solve(which, circuit).elementI.u).toBeCloseTo(-0.05, 6);
  });
});

describe("supply current where the solver has more to do", () => {
  const bench = (volts: number, iLimit: number): SimComponent => ({ id: "v", kind: "bench_psu", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: volts, iLimit } });

  /** The classic engine's worst disagreement with what its supply `through` carries, over 3 ms. */
  function worstError(circuit: SimCircuit, through: string, others: readonly string[] = []): { error: number; seen: Set<number> } {
    const engine = new SimEngine();
    engine.load(circuit);
    let error = 0;
    const seen = new Set<number>();
    for (let k = 0; k < 300; k++) {
      engine.step(1e-5);
      const elementI = engine.getElementI();
      const drawn = Math.abs(elementI[through]!) - others.reduce((sum, id) => sum + elementI[id]!, 0);
      error = Math.max(error, Math.abs(engine.getSupplyCurrent("u")! - drawn));
      seen.add(engine.digitalState.u ? 1 : 0);
    }
    return { error, seen };
  }

  // Loaded, the chip pulls its supply under its power-on level; unloaded, the
  // supply is back over it. The solve holds it off, so its draw is 0 although
  // the voltages read as a powered chip's.
  it("a 555 its supply cannot carry draws nothing while the solve holds it off (classic)", () => {
    const circuit = board(
      [source("v", 5), resistor("rs", 100), chip("u", "ne555"), resistor("load", 220)],
      ["v.pos", "rs.a"],
      ["rs.b", "u.8", "u.4"],
      ["v.neg", "u.1", "u.2", "u.6", "load.b"],
      ["u.3", "load.a"],
    );
    expect(worstError(circuit, "rs").error).toBeLessThan(1e-7);
    // A step taken back shows the solution before it, held as it was.
    const engine = new SimEngine();
    engine.load(circuit);
    for (let k = 0; k < 20; k++) engine.step(1e-5);
    engine.restoreState(engine.saveState());
    expect(engine.getSupplyCurrent("u")).toBe(0);
  });

  it("a 555 reads the output stage that was solved, not the one it has just switched to (classic)", () => {
    const { error, seen } = worstError(astable(source("v", 5), 1e-8), "v", ["ra"]);
    expect(seen.size, "both output levels were read").toBe(2);
    expect(error).toBeLessThan(1e-7);
  });

  it.each<[string, SimCircuit, string]>([
    ["a 7805 on a supply limited under its load", board(
      [bench(9, 0.03), chip("u", "reg-7805"), resistor("load", 100)],
      ["v.pos", "u.in"], ["v.neg", "u.gnd", "load.b"], ["u.out", "load.a"],
    ), "v"],
    ["a 7805 with no ground", board(
      [source("v", 9), chip("u", "reg-7805"), resistor("load", 100)],
      ["v.pos", "u.in"], ["v.neg", "load.b"], ["u.out", "load.a"],
    ), "v"],
    ["an LM317 without the headroom to start", board(
      [source("v", 5), chip("u", "lm317"), resistor("r1", 240), resistor("r2", 720), resistor("load", 100)],
      ["v.pos", "u.in"], ["v.neg", "r2.b", "load.b"], ["u.out", "r1.a", "load.a"], ["r1.b", "u.adj", "r2.a"],
    ), "v"],
  ])("%s is solved off, so it draws nothing (classic)", (_name, circuit, through) => {
    expect(worstError(circuit, through).error).toBeLessThan(1e-7);
  });

  it("a 7805 with no load still draws its own current (classic)", () => {
    const circuit = board([source("v", 9), chip("u", "reg-7805")], ["v.pos", "u.in"], ["v.neg", "u.gnd"]);
    expect(worstError(circuit, "v").error).toBeLessThan(1e-7);
    expect(solve("classic", circuit).parts.u!.supplyCurrent!.valueA).toBeCloseTo(6.5e-3, 6);
  });

  /** A free-running 555 and its timing chain on `supply`, whose + pin feeds nothing else. */
  const astable = (supply: SimComponent, capacitance = 1e-7): SimCircuit => {
    const plus = `${supply.id}.${supply.pins[0]!.id}`;
    const minus = `${supply.id}.${supply.pins[1]!.id}`;
    return board(
      [supply, chip("u", "ne555"), resistor("ra", 1000), resistor("rb", 10_000), resistor("load", 470),
        { id: "c", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance } }],
      [plus, "u.8", "u.4", "ra.a"],
      [minus, "u.1", "c.b", "load.b"],
      ["ra.b", "u.7", "rb.a"],
      ["rb.b", "u.2", "u.6", "c.a"],
      ["u.3", "load.a"],
    );
  };

  it.each<[string, SimComponent]>([
    ["an ideal supply", source("v", 5)],
    ["a battery", { id: "v", kind: "battery_pack", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 6, capacity: 2, internalResistance: 1 } }],
    ["a limited bench supply", { id: "v", kind: "bench_psu", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 6, iLimit: 0.1 } }],
  ])("a running 555 on %s balances its supply at every reading (core)", (_name, supply) => {
    const circuit = astable(supply);
    const core = new CoreEngine();
    core.load(circuit);
    const levels = new Set<boolean>();
    for (let k = 1; k <= 60; k++) {
      core.advance(k * 7.3e-5);
      const { u } = buildPhysicsTelemetry(core, circuit, true).components;
      const elementI = core.getElementI();
      levels.add(u!.current!.valueA > 1e-3);
      expect(Math.abs(u!.supplyCurrent!.valueA + elementI.ra! + elementI.v!), `sample ${k}`).toBeLessThan(1e-7);
    }
    expect(levels.size, "both output levels were read").toBe(2);
  });

  it.each(ENGINES)("a reload gives the new board's figure (%s)", (which) => {
    const engine = which === "core" ? new CoreEngine() : new SimEngine();
    const run = (seconds: number) => {
      if (engine instanceof CoreEngine) engine.advance(seconds);
      else for (let k = 0; k < 10; k++) engine.step(1e-4);
      return engine.getSupplyCurrent("u")!;
    };
    engine.load(timer(5, false));
    expect(run(1e-3)).toBeCloseTo(which === "core" ? 3e-3 : 2.667e-3, 5);
    engine.load(timer(15, false));
    expect(run(2e-3)).toBeCloseTo(which === "core" ? 10e-3 : 9e-3, 5);
  });

  it("reading it changes nothing", () => {
    const circuit = astable(source("v", 5));
    const [asked, silent] = [new CoreEngine(), new CoreEngine()];
    for (const core of [asked, silent]) core.load(circuit);
    for (let k = 1; k <= 20; k++) {
      asked.advance(k * 1e-4);
      silent.advance(k * 1e-4);
      asked.getSupplyCurrent("u");
    }
    expect(asked.getNetV()).toEqual(silent.getNetV());
    expect(asked.getElementI()).toEqual(silent.getElementI());
    expect(buildPhysicsTelemetry(asked, circuit, false).components.u?.supplyCurrent).toBeUndefined();
    expect(asked.getSupplyCurrent("ra")).toBeUndefined();
    expect(asked.getSupplyCurrent("no such part")).toBeUndefined();
  });
});
