/**
 * Transistors that switch each other over: the two-transistor blinker (the
 * astable multivibrator), the monostable, and the resistor-coupled latch.
 *
 * Two things stopped them. With identical halves the first solve lands on the
 * point where both transistors conduct equally. No real circuit can rest there,
 * but nothing in the equations moves it off. And at each flip the solution the
 * engine is following ends: the bipolar transistors have no junction
 * capacitance, so the pair snaps over in no time, to voltages volts away, and
 * Newton failed at every step size until the host stopped at its 10 ns floor.
 *
 * REFERENCES. The periods and the pulse width are ngspice 42's, on the same
 * circuits: .model npn/pnp(is=1e-14 bf=100 br=1 vaf=75/100 cje=1p cjc=1p),
 * level-1 nmos(vto=3.5 kp=0.6 lambda=0.02) with 55 pF gate-source and 5 pF
 * gate-drain capacitors, 25 C, reltol 1e-4, gear, steps of T/6500 or less.
 * With steps of T/20000 this engine is within 0.04% of every one of them. At
 * the hosts' step sizes backward Euler reads long, by 0.6% on a 555 (see
 * ACTIVE_H_MAX in headless.ts), which is the tolerance used here.
 */
import { describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../../src/host/headless.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type SimComponent = SimCircuit["components"][number];
type Kind = "bjt_npn" | "bjt_pnp" | "nmos" | "pmos";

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
const capacitor = (id: string, capacitance: number) => part(id, "capacitor", ["a", "b"], { capacitance });

// The part library's parameters.
const TRANSISTORS: Record<Kind, { pins: [string, string, string]; params: Record<string, number> }> = {
  bjt_npn: { pins: ["c", "b", "e"], params: { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 } },
  bjt_pnp: { pins: ["c", "b", "e"], params: { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 100 } },
  nmos: { pins: ["d", "g", "s"], params: { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 55e-12, cgd: 5e-12 } },
  pmos: { pins: ["d", "g", "s"], params: { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 40e-12, cgd: 20e-12 } },
};

interface BlinkerOptions {
  kind?: Kind;
  volts?: number;
  supply?: SimComponent;
  rc?: [number, number];
  rb?: [number, number];
  c?: [number, number];
  leds?: boolean;
  transistor?: Record<string, number>;
  extra?: SimComponent[];
}

/** Two transistors, each base (or gate) pulled up by its rb and coupled by a capacitor to the other's collector. */
function blinker(options: BlinkerOptions = {}): SimCircuit {
  const { kind = "bjt_npn", volts = 5, rc = [1_000, 1_000], rb = [47_000, 47_000], c = [1e-6, 1e-6] } = options;
  const { pins, params } = TRANSISTORS[kind];
  const [out, ctl, ref] = pins;
  // A PNP or PMOS circuit is the NPN one upside down.
  const [rail, common] = kind === "bjt_npn" || kind === "nmos" ? ["v.pos", "v.neg"] : ["v.neg", "v.pos"];
  const transistor = { ...params, ...options.transistor };
  const led = (id: string) => part(id, "led", ["a", "k"], { vf: 1.8 });
  return {
    components: [
      options.supply ?? part("v", "voltage_source", ["pos", "neg"], { voltage: volts }),
      resistor("rc1", rc[0]),
      resistor("rc2", rc[1]),
      resistor("rb1", rb[0]),
      resistor("rb2", rb[1]),
      capacitor("c1", c[0]),
      capacitor("c2", c[1]),
      part("q1", kind, pins, transistor),
      part("q2", kind, pins, transistor),
      ...(options.leds ? [led("d1"), led("d2")] : []),
      ...(options.extra ?? []),
    ],
    wires: [
      ...(options.leds
        ? [wire("d1.a", rail), wire("d1.k", "rc1.a"), wire("d2.a", rail), wire("d2.k", "rc2.a")]
        : [wire("rc1.a", rail), wire("rc2.a", rail)]),
      wire("rb1.a", rail),
      wire("rb2.a", rail),
      wire("rc1.b", `q1.${out}`),
      wire("rc2.b", `q2.${out}`),
      wire("rb1.b", `q1.${ctl}`),
      wire("rb2.b", `q2.${ctl}`),
      wire("c1.a", `q1.${out}`),
      wire("c1.b", `q2.${ctl}`),
      wire("c2.a", `q2.${out}`),
      wire("c2.b", `q1.${ctl}`),
      wire(`q1.${ref}`, common),
      wire(`q2.${ref}`, common),
    ],
  };
}

/** Times a transistor's output voltage (against its emitter or source) falls through `level`: the moments it turns on. */
class TurnOns {
  readonly times: number[] = [];
  private _last: { t: number; v: number } | null = null;
  constructor(private readonly _level: number) {}
  push(t: number, v: number): void {
    const last = this._last;
    if (last && last.v > this._level && v <= this._level) {
      this.times.push(last.t + ((t - last.t) * (last.v - this._level)) / (last.v - v));
    }
    this._last = { t, v };
  }
  /** Mean period, leaving out the start-up cycles. */
  period(): number {
    const settled = this.times.slice(3);
    if (settled.length < 3) return Number.NaN;
    return (settled[settled.length - 1]! - settled[0]!) / (settled.length - 1);
  }
}

function output(engine: SimEngine, id = "q1"): (netV: Record<string, number>) => number {
  const comp = engine.loadedComponents().find((c) => c.id === id)!;
  const out = engine.getNetIdForPin(id, comp.pins[0]!.id)!;
  const ref = engine.getNetIdForPin(id, comp.pins[2]!.id)!;
  return (netV) => Math.abs(netV[out]! - netV[ref]!);
}

function run(circuit: SimCircuit, durationS: number, level: number) {
  const runner = new HeadlessRunner();
  runner.load(circuit);
  const read = output(runner.engine);
  const turnOns = new TurnOns(level);
  const result = runner.run({ durationS, onSample: (s) => turnOns.push(s.simTime, read(s.netV)) });
  return { runner, result, turnOns };
}

const FORMULA_S = Math.LN2 * (47e3 * 1e-6 + 47e3 * 1e-6);

describe("two-transistor blinker", () => {
  it("starts by itself with identical halves, keeps running, and does the same every time", () => {
    const first = run(blinker(), 1, 1.75);
    expect(first.result.hitMinStep).toBe(false);
    expect(first.result.simulatedS).toBeCloseTo(1, 9);
    expect(first.turnOns.times.length).toBeGreaterThanOrEqual(14);
    const periods = first.turnOns.times.slice(3).map((t, i, all) => (i ? t - all[i - 1]! : null)).filter((p) => p !== null);
    expect(Math.max(...periods) / Math.min(...periods)).toBeLessThan(1.001);

    expect(run(blinker(), 1, 1.75).turnOns.times).toEqual(first.turnOns.times);
  });

  it.each<[string, BlinkerOptions, number, number]>([
    ["5 V", {}, 6.77252e-2, 0.7],
    ["3 V", { volts: 3 }, 6.93431e-2, 0.7],
    ["9 V", { volts: 9 }, 6.6619e-2, 0.7],
    ["unequal base resistors", { rb: [22e3, 68e3] }, 6.53401e-2, 0.7],
    ["unequal capacitors", { c: [10e-6, 1e-6] }, 3.6678e-1, 3],
    ["PNP", { kind: "bjt_pnp" }, 6.77355e-2, 0.7],
  ])("has ngspice's period: %s", (_name, options, reference, durationS) => {
    const { result, turnOns } = run(blinker(options), durationS, 0.35 * (options.volts ?? 5));
    expect(result.hitMinStep).toBe(false);
    expect(Math.abs(turnOns.period() / reference - 1)).toBeLessThan(6e-3);
  });

  it("is close to the textbook 0.693 (R1C1 + R2C2) at 9 V, where the junction drops matter least", () => {
    const { turnOns } = run(blinker({ volts: 9 }), 0.7, 3);
    expect(Math.abs(turnOns.period() / FORMULA_S - 1)).toBeLessThan(0.03);
  });

  it("runs with 10 uF capacitors, whose failed steps end a hair above the host's minimum", () => {
    const { result, turnOns } = run(blinker({ c: [10e-6, 10e-6] }), 6, 1.75);
    expect(result.hitMinStep).toBe(false);
    expect(turnOns.times.length).toBeGreaterThanOrEqual(8);
  });

  it.each<[string, BlinkerOptions]>([
    ["9 V", { volts: 9 }],
    ["a battery", { supply: part("v", "battery_pack", ["pos", "neg"], { voltage: 6, rInternal: 0.9, capacityAh: 2.5, charge: 1 }) }],
  ])("lights LEDs in the collectors on %s, with the period of a fine-step run", (_name, options) => {
    const circuit = blinker({ ...options, leds: true, rc: [470, 470] });
    const { result, turnOns } = run(circuit, 0.5, 2);
    expect(result.hitMinStep).toBe(false);
    // Six decades of step size apart: the flips are what costs, not the wait.
    expect(result.acceptedSteps / turnOns.times.length).toBeLessThan(500);

    const engine = new SimEngine();
    engine.load(circuit);
    const read = output(engine);
    const fine = new TurnOns(2);
    let h = 1e-5;
    while (engine.simTime < 0.5) {
      const before = engine.saveState();
      engine.step(h);
      if (!engine.lastConverged) {
        engine.restoreState(before);
        expect(h).toBeGreaterThan(1e-8);
        h = Math.max(1e-8, h / 4);
        continue;
      }
      fine.push(engine.simTime, read(engine.getNetV()));
      h = Math.min(1e-5, h * 2);
    }
    expect(Math.abs(turnOns.period() / fine.period() - 1)).toBeLessThan(6e-3);
  });

  it("starts when its supply is switched on mid-run, from nothing", () => {
    const supply = part("v", "pulse_source", ["pos", "neg"], { v1: 0, v2: 5, td: 10e-3, tr: 1e-6, tf: 1e-6, pw: 10, per: 100 });
    const { result, turnOns } = run(blinker({ supply }), 0.7, 1.75);
    expect(result.hitMinStep).toBe(false);
    expect(Math.abs(turnOns.period() / 6.77252e-2 - 1)).toBeLessThan(6e-3);
  });

  it("starts with a loose 1000 uF capacitor on the board", () => {
    const { turnOns } = run(blinker({ extra: [capacitor("loose", 1e-3)] }), 0.7, 1.75);
    expect(Math.abs(turnOns.period() / 6.77252e-2 - 1)).toBeLessThan(6e-3);
  });

  it("runs on MOSFETs whose threshold lets the gates swing below it", () => {
    const { result, turnOns } = run(blinker({ kind: "nmos", transistor: { vto: 3.5, k: 0.3 } }), 0.9, 1.75);
    expect(result.hitMinStep).toBe(false);
    expect(Math.abs(turnOns.period() / 8.369e-2 - 1)).toBeLessThan(1e-2);
  });

  // Nothing holds a gate at its threshold the way a base-emitter junction
  // does, so both gates charge towards the supply and both MOSFETs end up on.
  // ngspice does the same (both drains at 0.029 V after 0.6 s).
  it.each<[string, number, BlinkerOptions]>([
    // The limit is met while the pair snaps over, so the supply changes
    // regime inside the flip.
    ["identical halves", 9.5e-3, {}],
    ["identical halves", 5.5e-3, {}],
    ["unequal halves", 12e-3, { rc: [1_000, 470], rb: [47_000, 22_000] }],
  ])("runs on a bench supply at its current limit: %s, %f A", (_name, iLimit, options) => {
    const supply = part("v", "bench_psu", ["pos", "neg"], { voltage: 5, iLimit });
    const { result, turnOns } = run(blinker({ ...options, supply }), 0.3, 1.5);
    expect(result.hitMinStep).toBe(false);
    expect(turnOns.times.length).toBeGreaterThan(3);
  });

  it("starts both of two identical blinkers on one board", () => {
    // Two unstable balance points at once: together they leave the sign of
    // the whole matrix's determinant as it is.
    const circuit = blinker();
    const second = blinker();
    const rename = (id: string) => (id === "v" ? id : `second_${id}`);
    circuit.components.push(...second.components.filter((c) => c.id !== "v").map((c) => ({ ...c, id: rename(c.id) })));
    circuit.wires.push(
      ...second.wires.map((w) => ({ ...w, from_component: rename(w.from_component), to_component: rename(w.to_component) })),
    );
    const runner = new HeadlessRunner();
    runner.load(circuit);
    const reads = [output(runner.engine, "q1"), output(runner.engine, "second_q1")];
    const turnOns = reads.map(() => new TurnOns(1.75));
    runner.run({ durationS: 0.8, onSample: (s) => reads.forEach((read, i) => turnOns[i]!.push(s.simTime, read(s.netV))) });
    for (const each of turnOns) expect(Math.abs(each.period() / 6.77252e-2 - 1)).toBeLessThan(0.006);
  });

  it("replays the same from a restored state", () => {
    const engine = new SimEngine();
    engine.load(blinker());
    const read = output(engine);
    const advance = (until: number): number[] => {
      const out: number[] = [];
      let h = 1e-5;
      while (engine.simTime < until) {
        const before = engine.saveState();
        engine.step(h);
        if (engine.lastConverged) {
          out.push(engine.simTime, read(engine.getNetV()));
          h = Math.min(1e-4, h * 2);
        } else {
          expect(h).toBeGreaterThan(1e-8);
          engine.restoreState(before);
          h = Math.max(1e-8, h / 4);
        }
      }
      return out;
    };
    advance(0.02);
    const saved = engine.saveState();
    const first = advance(0.1);
    engine.restoreState(saved);
    expect(advance(0.1)).toEqual(first);
  });

  it.each<Kind>(["nmos", "pmos"])("stops with both low-threshold MOSFETs on, as ngspice's does: %s", (kind) => {
    const { runner, result } = run(blinker({ kind }), 0.6, 1.75);
    expect(result.hitMinStep).toBe(false);
    const { netV } = runner.snapshot();
    expect(output(runner.engine, "q1")(netV)).toBeLessThan(0.05);
    expect(output(runner.engine, "q2")(netV)).toBeLessThan(0.05);
  });
});

describe("two-transistor monostable", () => {
  it.each<Kind>(["bjt_npn", "bjt_pnp"])("gives one pulse of ngspice's width per trigger: %s", (kind) => {
    const { pins, params } = TRANSISTORS[kind];
    const sign = kind === "bjt_npn" ? 1 : -1;
    const circuit: SimCircuit = {
      components: [
        part("v", "voltage_source", ["pos", "neg"], { voltage: 5 * sign }),
        part("trigger", "pulse_source", ["pos", "neg"], { v1: 0, v2: 5 * sign, td: 5e-3, tr: 1e-6, tf: 1e-6, pw: 1e-3, per: 1 }),
        resistor("rt", 10e3),
        resistor("rf", 10e3),
        resistor("rc1", 1e3),
        resistor("rc2", 1e3),
        resistor("rb2", 47e3),
        capacitor("c1", 1e-6),
        part("q1", kind, pins, params),
        part("q2", kind, pins, params),
      ],
      wires: [
        wire("v.pos", "rc1.a"),
        wire("v.pos", "rc2.a"),
        wire("v.pos", "rb2.a"),
        wire("rc1.b", "q1.c"),
        wire("rc2.b", "q2.c"),
        wire("rb2.b", "q2.b"),
        wire("c1.a", "q1.c"),
        wire("c1.b", "q2.b"),
        wire("rf.a", "q2.c"),
        wire("rf.b", "q1.b"),
        wire("trigger.pos", "rt.a"),
        wire("rt.b", "q1.b"),
        wire("trigger.neg", "v.neg"),
        wire("q1.e", "v.neg"),
        wire("q2.e", "v.neg"),
      ],
    };
    const runner = new HeadlessRunner();
    runner.load(circuit);
    const read = output(runner.engine, "q2");
    const edges: number[] = [];
    let high: boolean | null = null;
    const result = runner.run({
      durationS: 0.1,
      onSample: (s) => {
        const now = read(s.netV) > 2.5;
        if (high !== null && now !== high) edges.push(s.simTime);
        high = now;
      },
    });
    expect(result.hitMinStep).toBe(false);
    expect(edges).toHaveLength(2);
    expect(edges[0]).toBeCloseTo(5e-3, 5);
    expect(Math.abs((edges[1]! - edges[0]!) / 35.1638e-3 - 1)).toBeLessThan(6e-3);
  });
});

const latch = (rc1: number, rc2: number, kind: "bjt_npn" | "bjt_pnp" = "bjt_npn"): SimCircuit => ({
  components: [
    part("v", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    resistor("rc1", rc1),
    resistor("rc2", rc2),
    resistor("rx1", 10e3),
    resistor("rx2", 10e3),
    part("q1", kind, ["c", "b", "e"], TRANSISTORS.bjt_npn.params),
    part("q2", kind, ["c", "b", "e"], TRANSISTORS.bjt_npn.params),
  ],
  wires: [
    wire(kind === "bjt_npn" ? "v.pos" : "v.neg", "rc1.a"),
    wire(kind === "bjt_npn" ? "v.pos" : "v.neg", "rc2.a"),
    wire("rc1.b", "q1.c"),
    wire("rc2.b", "q2.c"),
    wire("q1.c", "rx1.a"),
    wire("rx1.b", "q2.b"),
    wire("q2.c", "rx2.a"),
    wire("rx2.b", "q1.b"),
    wire("q1.e", kind === "bjt_npn" ? "v.neg" : "v.pos"),
    wire("q2.e", kind === "bjt_npn" ? "v.neg" : "v.pos"),
  ],
});

describe("two transistors coupled by resistors", () => {
  it.each([0.05, 1])("comes to rest that way on a bench supply too: %f A", (iLimit) => {
    const circuit = latch(1_000, 1_000);
    circuit.components[0] = part("v", "bench_psu", ["pos", "neg"], { voltage: 5, iLimit });
    const engine = new SimEngine();
    engine.load(circuit);
    engine.step(1e-3);
    expect(output(engine, "q1")(engine.getNetV())).toBeGreaterThan(4);
    expect(output(engine, "q2")(engine.getNetV())).toBeLessThan(0.2);
  });

  it.each<[number, number]>([[1_010, 1_000], [1_000, 1_010], [1_100, 1_000], [1_000, 1_100]])(
    "falls to the same side built with PNP transistors, upside down: %i and %i ohm",
    (rc1, rc2) => {
      const on = (kind: "bjt_npn" | "bjt_pnp") => {
        const engine = new SimEngine();
        engine.load(latch(rc1, rc2, kind));
        engine.step(1e-3);
        return ["q1", "q2"].filter((id) => output(engine, id)(engine.getNetV()) < 0.2);
      };
      expect(on("bjt_npn")).toHaveLength(1);
      expect(on("bjt_pnp")).toEqual(on("bjt_npn"));
    },
  );

  it.each([
    // Exactly matched: the documented side, the earlier net high.
    [1_000, 1_000, "q1"],
    // Otherwise the parts decide: the smaller collector resistor's side rises first.
    [1_010, 1_000, "q2"],
    [1_000, 1_010, "q1"],
    [1_100, 1_000, "q2"],
    [1_500, 1_000, "q2"],
  ])("comes to rest with one on and one off: %i and %i ohm", (rc1, rc2, off) => {
    const engine = new SimEngine();
    engine.load(latch(rc1, rc2));
    for (let i = 0; i < 20; i++) {
      engine.step(1e-3);
      expect(engine.lastConverged).toBe(true);
    }
    const on = off === "q1" ? "q2" : "q1";
    expect(output(engine, off)(engine.getNetV())).toBeGreaterThan(4);
    expect(output(engine, on)(engine.getNetV())).toBeLessThan(0.2);
  });
});

// A chip on a battery of its own. Its supply is tied to the pair's only through
// `join`, so while the pair is let fall from the balance point the chip's
// ground is still moving, and its gates pass their thresholds on the way.
describe("two transistors beside a chip on a second battery", () => {
  const battery = (id: string, rInternal = 0.5) =>
    part(id, "battery_pack", ["pos", "neg"], { voltage: 5, rInternal, capacityAh: 2, charge: 1 });

  /** Six inverters in a row on battery `second`; its negative end meets v.neg through `join`, or nothing if null. */
  function withInverters(circuit: SimCircuit, join: number | null, rInternal?: number): SimCircuit {
    const pins = ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"];
    return {
      components: [
        battery("v"),
        battery("second", rInternal),
        part("ic", "74ls04", pins),
        ...circuit.components.filter((c) => c.id !== "v"),
        ...(join === null ? [] : [resistor("join", join)]),
      ],
      wires: [
        wire("second.pos", "ic.vcc"),
        wire("second.neg", "ic.gnd"),
        ...[1, 2, 3, 4, 5].map((n) => wire(`ic.${n}y`, `ic.${n + 1}a`)),
        ...circuit.wires,
        ...(join === null ? [] : [wire("join.a", "v.neg"), wire("join.b", "second.neg")]),
      ],
    };
  }

  const JOINS: [string, number | null][] = [
    ["1 ohm", 1],
    ["1 kohm", 1e3],
    ["1 Mohm", 1e6],
    ["nothing", null],
  ];

  it.each(JOINS)("blinks as it does alone, the grounds joined by %s", (_, join) => {
    const circuit = blinker({ c: [1e-7, 1e-7] });
    const alone = { ...circuit, components: circuit.components.map((c) => (c.id === "v" ? battery("v") : c)) };
    const expected = run(alone, 0.06, 1.75).turnOns.period();
    const { result, turnOns } = run(withInverters(circuit, join), 0.06, 1.75);
    expect(result.hitMinStep).toBe(false);
    expect(Math.abs(turnOns.period() / expected - 1)).toBeLessThan(0.006);
  });

  it.each(JOINS)("rests with one on and one off, on the side it takes alone, the grounds joined by %s", (_, join) => {
    for (const [rc1, rc2] of [[1_000, 1_000], [1_010, 1_000], [1_000, 1_010]] as const) {
      const outputs = (circuit: SimCircuit) => {
        const engine = new SimEngine();
        engine.load(circuit);
        engine.step(1e-3);
        expect(engine.lastConverged).toBe(true);
        return ["q1", "q2"].map((id) => output(engine, id)(engine.getNetV()));
      };
      const alone = outputs(latch(rc1, rc2));
      const beside = outputs(withInverters(latch(rc1, rc2), join));
      expect(Math.max(...beside)).toBeGreaterThan(4);
      expect(Math.min(...beside)).toBeLessThan(0.2);
      expect(beside[0]! > beside[1]!).toBe(alone[0]! > alone[1]!);
    }
  });

  // A flat battery: an output that drives its load pulls it below the chip's
  // power-on level, so the engine holds the chip off. It has to in the steps
  // the pair switches in too.
  it.each([JOINS[1]!, JOINS[3]!])("blinks beside a battery too weak to run its chip, the grounds joined by %s", (_, join) => {
    const circuit = withInverters(blinker({ c: [1e-7, 1e-7] }), join, 300);
    circuit.components.push(resistor("load", 330));
    circuit.wires.push(wire("ic.1y", "load.a"), wire("load.b", "ic.gnd"));
    const { runner, result, turnOns } = run(circuit, 0.024, 1.75);
    expect(result.hitMinStep).toBe(false);
    const { engine } = runner;
    const above = (pin: string) => engine.getNetV()[engine.getNetIdForPin("ic", pin)!]! - engine.getNetV()[engine.getNetIdForPin("ic", "gnd")!]!;
    expect(above("vcc")).toBeGreaterThan(4.9);
    expect(above("1y")).toBeLessThan(0.1);
    // The period it has alone, once the start-up cycle is over.
    const [second, third] = turnOns.times.slice(-2) as [number, number];
    expect(turnOns.times.length).toBeGreaterThanOrEqual(3);
    expect(Math.abs((third - second) / 6.805e-3 - 1)).toBeLessThan(0.01);
  });

  it("rests on one side with a collector wired to a bus buffer's enable pin, which turns its outputs on and off", () => {
    const circuit = latch(1_000, 1_005);
    circuit.components.push(
      battery("second"),
      part("bus", "74ls245", ["vcc", "gnd", "/oe", "dir", "a1", "b1"]),
      resistor("join", 1e3),
    );
    circuit.wires.push(
      wire("second.pos", "bus.vcc"),
      wire("second.neg", "bus.gnd"),
      wire("bus.dir", "second.pos"),
      wire("bus.a1", "second.pos"),
      wire("bus./oe", "q2.c"),
      wire("join.a", "v.neg"),
      wire("join.b", "second.neg"),
    );
    const engine = new SimEngine();
    engine.load(circuit);
    engine.step(1e-3);
    const outputs = ["q1", "q2"].map((id) => output(engine, id)(engine.getNetV()));
    expect(Math.max(...outputs)).toBeGreaterThan(4);
    expect(Math.min(...outputs)).toBeLessThan(0.2);
  });
});
