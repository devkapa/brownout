/**
 * A latch built from two transistors keeps the side a button set, and a
 * two-transistor blinker its beat, whatever else is pressed.
 *
 * Every button press is a load() of an edited circuit, and load() solves its
 * first point from zero volts. Capacitors and logic chips carry their state
 * across; a transistor latch holds its side in nothing but its voltages, so
 * letting go of the button put it back on the side it powers up on, and any
 * press flipped a blinker over.
 */
import { describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../../src/host/headless.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type SimComponent = SimCircuit["components"][number];
type Kind = "bjt_npn" | "bjt_pnp" | "nmos" | "pmos";

const TRANSISTORS: Record<Kind, { pins: [string, string, string]; params: Record<string, number> }> = {
  bjt_npn: { pins: ["c", "b", "e"], params: { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 } },
  bjt_pnp: { pins: ["c", "b", "e"], params: { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 100 } },
  nmos: { pins: ["d", "g", "s"], params: { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 55e-12, cgd: 5e-12 } },
  pmos: { pins: ["d", "g", "s"], params: { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 40e-12, cgd: 20e-12 } },
};

const part = (id: string, kind: string, pins: string[], params: Record<string, number> = {}): SimComponent => ({
  id,
  kind,
  pins: pins.map((pin) => ({ id: pin })),
  params,
});
const wire = (from: string, to: string) => {
  const [a, ap] = from.split(".") as [string, string];
  const [b, bp] = to.split(".") as [string, string];
  return { from_component: a, from_pin: ap, to_component: b, to_pin: bp };
};
const resistor = (id: string, resistance: number) => part(id, "resistor", ["a", "b"], { resistance });

interface LatchOptions {
  kind?: Kind;
  loads?: [number, number];
  /** The button held down: `off1` and `off2` short that transistor's base to its emitter. */
  pressed?: "off1" | "off2" | null;
  volts?: number;
  extra?: SimComponent[];
}

function latch({ kind = "bjt_npn", loads = [1_000, 1_000], pressed = null, volts = 5, extra = [] }: LatchOptions): SimCircuit {
  const { pins, params } = TRANSISTORS[kind];
  const [out, control, common] = pins;
  // A PNP or PMOS latch is the NPN one upside down.
  const [rail, reference] = kind === "bjt_npn" || kind === "nmos" ? ["v.pos", "v.neg"] : ["v.neg", "v.pos"];
  return {
    components: [
      part("v", "voltage_source", ["pos", "neg"], { voltage: volts }),
      resistor("rc1", loads[0]),
      resistor("rc2", loads[1]),
      resistor("rx1", 10e3),
      resistor("rx2", 10e3),
      part("q1", kind, pins, params),
      part("q2", kind, pins, params),
      part("off1", "push_button", ["a", "b"], { closed: pressed === "off1" ? 1 : 0 }),
      part("off2", "push_button", ["a", "b"], { closed: pressed === "off2" ? 1 : 0 }),
      ...extra,
    ],
    wires: [
      wire(rail!, "rc1.a"),
      wire(rail!, "rc2.a"),
      wire("rc1.b", `q1.${out}`),
      wire("rc2.b", `q2.${out}`),
      wire(`q1.${out}`, "rx1.a"),
      wire("rx1.b", `q2.${control}`),
      wire(`q2.${out}`, "rx2.a"),
      wire("rx2.b", `q1.${control}`),
      wire(`q1.${common}`, reference!),
      wire(`q2.${common}`, reference!),
      wire("off1.a", `q1.${control}`),
      wire("off1.b", reference!),
      wire("off2.a", `q2.${control}`),
      wire("off2.b", reference!),
    ],
  };
}

/** A blinker of 1 uF and 47 kohm, 65 ms a cycle, beside a button and resistor it has nothing to do with. */
function blinkerBesideButton(pressed: boolean): SimCircuit {
  const { pins, params } = TRANSISTORS.bjt_npn;
  return {
    components: [
      part("v", "voltage_source", ["pos", "neg"], { voltage: 5 }),
      ...["1", "2"].flatMap((i) => [
        resistor(`rc${i}`, 1_000),
        resistor(`rb${i}`, 47_000),
        part(`c${i}`, "capacitor", ["a", "b"], { capacitance: 1e-6 }),
        part(`q${i}`, "bjt_npn", pins, params),
      ]),
      part("button", "push_button", ["a", "b"], { closed: pressed ? 1 : 0 }),
      resistor("load", 1_000),
    ],
    wires: [
      ...[["1", "2"], ["2", "1"]].flatMap(([i, other]) => [
        wire("v.pos", `rc${i}.a`),
        wire("v.pos", `rb${i}.a`),
        wire(`rc${i}.b`, `q${i}.c`),
        wire(`rb${i}.b`, `q${i}.b`),
        wire(`q${i}.c`, `c${i}.a`),
        wire(`c${i}.b`, `q${other}.b`),
        wire(`q${i}.e`, "v.neg"),
      ]),
      wire("v.pos", "button.a"),
      wire("button.b", "load.a"),
      wire("load.b", "v.neg"),
    ],
  };
}

const volts = (runner: HeadlessRunner, comp: string, pin: string): number => {
  const net = runner.engine.nets.find((n) => n.pins.some(([id, name]) => id === comp && name === pin))!;
  return runner.engine.getNetV()[net.id] ?? 0;
};

/** The transistors that are on, each with next to nothing across it. */
const on = (runner: HeadlessRunner, kind: Kind): string[] => {
  const [out, , common] = TRANSISTORS[kind].pins;
  return ["q1", "q2"].filter((id) => Math.abs(volts(runner, id, out) - volts(runner, id, common)) < 0.3);
};

/** Load each circuit into the same running engine, run it, and note which transistors are on. */
function through(kind: Kind, circuits: SimCircuit[]): string[][] {
  const runner = new HeadlessRunner();
  return circuits.map((circuit) => {
    runner.load(circuit);
    expect(runner.engine.lastConverged).toBe(true);
    const loaded = on(runner, kind);
    runner.run({ durationS: 1e-3 });
    const settled = on(runner, kind);
    // Right from the load on: no glitch for a chip or a scope to see. A
    // MOSFET's gate charge takes its microsecond to move.
    if (kind === "bjt_npn" || kind === "bjt_pnp") expect(loaded).toEqual(settled);
    return settled;
  });
}

describe("a transistor latch set by buttons", () => {
  const kinds: Kind[] = ["bjt_npn", "bjt_pnp", "nmos", "pmos"];
  // Matched halves, and loads that favour one side at power-up.
  const loads: [number, number][] = [[1_000, 1_000], [1_500, 1_000], [1_000, 1_500]];

  it.each(kinds.flatMap((kind) => loads.map((pair) => [kind, pair] as const)))(
    "remembers which was pressed last: %s, loads %j",
    (kind, pair) => {
      const at = (pressed: LatchOptions["pressed"]) => latch({ kind, loads: pair, pressed });
      const seen = through(kind, [at("off1"), at(null), at("off2"), at(null), at("off1"), at(null), at(null)]);
      expect(seen).toEqual([["q2"], ["q2"], ["q1"], ["q1"], ["q2"], ["q2"], ["q2"]]);
    },
  );

  it("remembers through an edit elsewhere on the board", () => {
    for (const [pressed, side] of [["off1", "q2"], ["off2", "q1"]] as const) {
      const edited = latch({ extra: [resistor("spare", 470)] });
      edited.wires.push(wire("spare.a", "v.pos"), wire("spare.b", "v.neg"));
      // A part added ahead of the rest renames the nets.
      edited.components.reverse();
      expect(through("bjt_npn", [latch({ pressed }), latch({}), edited])).toEqual([[side], [side], [side]]);
    }
  });

  it("remembers through a load that is hard to solve, or cannot be", () => {
    // A NAND latch getting its first power keeps the load's plain first solve from converging.
    const nands = part("u", "74ls00", "1a 1b 1y 2a 2b 2y gnd 3y 3a 3b 4y 4a 4b vcc".split(" "));
    const beside = (pressed: LatchOptions["pressed"], powered: boolean, clash = false): SimCircuit => {
      const extra = [nands, part("power", "push_button", ["a", "b"], { closed: powered ? 1 : 0 })];
      // Two ideal sources of different voltage across each other have no solution.
      if (clash) extra.push(part("clash", "voltage_source", ["pos", "neg"], { voltage: 3 }));
      const circuit = latch({ pressed, extra });
      circuit.wires.push(
        wire("v.pos", "power.a"), wire("power.b", "u.vcc"), wire("v.neg", "u.gnd"), wire("v.pos", "u.1a"), wire("v.pos", "u.2a"),
        wire("u.1y", "u.2b"), wire("u.2y", "u.1b"), ...(clash ? [wire("clash.pos", "v.pos"), wire("clash.neg", "v.neg")] : []),
      );
      return circuit;
    };
    for (const [pressed, side] of [["off1", "q2"], ["off2", "q1"]] as const) {
      const runs = through("bjt_npn", [beside(pressed, false), beside(null, false), beside(null, true), beside(null, false), beside(null, true)]);
      expect(runs).toEqual(runs.map(() => [side]));

      const runner = new HeadlessRunner();
      runner.load(beside(pressed, false));
      runner.load(beside(null, false));
      runner.load(beside(null, false, true));
      expect(runner.engine.lastConverged).toBe(false);
      runner.load(beside(null, false));
      expect(on(runner, "bjt_npn")).toEqual([side]);
    }
  });

  it("forgets when its supply goes away, and powers up on the side it always does", () => {
    for (const pair of [[1_000, 1_000], [1_500, 1_000], [1_000, 1_500]] as [number, number][]) {
      const fresh = new HeadlessRunner();
      fresh.load(latch({ loads: pair }));
      for (const pressed of ["off1", "off2"] as const) {
        const runner = new HeadlessRunner();
        for (const options of [{ pressed }, {}, { volts: 0 }]) {
          runner.load(latch({ loads: pair, ...options }));
          runner.run({ durationS: 1e-3 });
        }
        runner.load(latch({ loads: pair }));
        expect(runner.engine.getNetV()).toEqual(fresh.engine.getNetV());
      }
    }
  });

  it("keeps a blinker's beat while an unrelated button is pressed", () => {
    const flips = (pressing: boolean): number[] => {
      const runner = new HeadlessRunner();
      runner.load(blinkerBesideButton(false));
      const times: number[] = [];
      let last = volts(runner, "q1", "c") > 2.5;
      for (let i = 0; i < 30; i++) {
        if (pressing) runner.load(blinkerBesideButton(i % 2 === 0));
        runner.run({
          durationS: 3.7e-3,
          onSample: ({ simTime }) => {
            const high = volts(runner, "q1", "c") > 2.5;
            if (high !== last) times.push(simTime);
            last = high;
          },
        });
      }
      return times;
    };
    const alone = flips(false);
    const pressed = flips(true);
    expect(alone.length).toBeGreaterThanOrEqual(4);
    expect(pressed).toHaveLength(alone.length);
    // Each load starts over with small steps, which read a cycle a little shorter.
    pressed.forEach((time, i) => expect(Math.abs(time - alone[i]!)).toBeLessThan(0.2e-3));
  });

  it("solves exactly as a new circuit does when only one side is possible", () => {
    const fresh = new HeadlessRunner();
    fresh.load(latch({ pressed: "off1" }));
    const reloaded = new HeadlessRunner();
    reloaded.load(latch({ pressed: "off2" }));
    reloaded.load(latch({ pressed: "off1" }));
    expect(reloaded.engine.getNetV()).toEqual(fresh.engine.getNetV());
  });
});
