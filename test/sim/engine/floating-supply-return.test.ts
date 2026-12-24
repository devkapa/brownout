/**
 * A second supply that nothing really ties to the first froze the simulation
 * at t = 0. Found by a random-circuit run: two Unos on USB, one of them wired
 * to a 74LS04 and to an open push button. An unconnected board's section got
 * its voltage reference at its lowest net, here D13 and the button's open
 * contact, which conduct to nothing. Its 5V and GND were left on the 1e-12 S
 * node shunts, whose balance shifts by volts when the 74LS04's outputs
 * switch, so the outputs drove the floating input across its own threshold
 * and Newton alternated at every step size. Sections with a board and no
 * other source now take their reference at the board's GND.
 *
 * The same happened with the reference in the right place when a part joined
 * the two supplies' circuits by a path that does not conduct: two boards that
 * share a signal wire but no ground, a ground wired through an open button.
 * Such a supply is held where it was while nothing conducts.
 */
import { avrRunningEngine } from "../../helpers/avr-running-engine.js";
import { afterEach, describe, expect, it } from "vitest";
import { ARDUINO_NANO_PINS, cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { setLinearSystemBackendForTests } from "../../../src/sim/engine/linear-system.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];

const part = (id: string, kind: string, pins: readonly string[], params: Record<string, number | string> = {}): Component =>
  ({ id, kind, pins: pins.map((pinId) => ({ id: pinId })), params });

const BOARD_PINS = {
  arduino_uno: cloneArduinoUnoPins().map((pin) => pin.id),
  arduino_nano: ARDUINO_NANO_PINS.map((pin) => pin.id),
  raspberry_pi_pico: ["gp0", "gp1", "gp13", "3v3", "3v3_en", "vsys", "vbus", "gnd"],
};
type Board = keyof typeof BOARD_PINS;

const board = (id: string, kind: Board = "arduino_uno"): Component =>
  part(id, kind, BOARD_PINS[kind], { vcc: kind === "raspberry_pi_pico" ? 3.3 : 5, usb_power: 1 });
const battery = (id: string, voltage = 5): Component =>
  part(id, "battery_pack", ["pos", "neg"], { voltage, rInternal: 0.5, capacityAh: 2, charge: 1 });
const button = (id: string, closed: 0 | 1): Component => part(id, "push_button", ["a", "b"], { closed });
const resistor = (id: string, resistance: number): Component => part(id, "resistor", ["a", "b"], { resistance });
const capacitor = (id: string, capacitance: number): Component => part(id, "capacitor", ["a", "b"], { capacitance });
const inverter = (id: string): Component =>
  part(id, "74ls04", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]);
/** A 0 to 5 V square wave. */
const clock = (id: string, frequency = 1000, delay = 0): Component => part(id, "clock", ["pos", "neg"], { frequency, delay });
const sine = (id: string, frequency = 700, amplitude = 3, phaseDeg = 0): Component =>
  part(id, "signal_gen", ["pos", "neg"], { waveform: "sine", amplitude, offset: 0, frequency, phaseDeg, rSource: 50, enabled: 1 });
const relay = (id: string): Component =>
  part(id, "relay", ["coil_a", "coil_b", "com", "no", "nc"], { coilR: 100, coilL: 0.01 });

/** Wires as "part.pin part.pin". */
const circuit = (components: Component[], ...wires: string[]): SimCircuit => ({
  components,
  wires: wires.map((wire) => {
    const [[fromComponent, fromPin], [toComponent, toPin]] = wire.split(" ").map((end) => end.split("."));
    return { from_component: fromComponent!, from_pin: fromPin!, to_component: toComponent!, to_pin: toPin! };
  }),
});

const heldReturns = (engine: SimEngine): ReadonlyMap<number, number> =>
  (engine as unknown as { _heldReturns: ReadonlyMap<number, number> })._heldReturns;

const volts = (engine: SimEngine, pin: string): number => {
  const [componentId, pinId] = pin.split(".");
  return engine.getNetV()[engine.getNetIdForPin(componentId!, pinId!)!]!;
};

function load(loaded: SimCircuit): SimEngine {
  const engine = avrRunningEngine();
  engine.load(loaded);
  return engine;
}

function stepAll(engine: SimEngine, steps: number, h = 1e-4, each?: (i: number) => void): void {
  for (let i = 0; i < steps; i++) {
    engine.step(h);
    expect(engine.lastConverged, `step ${i}`).toBe(true);
    each?.(i);
  }
}

/** An inverter pair on `supply`'s rails, its first input on `input`. */
const inverterWires = (supply: string, vcc: string, gnd: string, input: string): string[] => [
  `${supply}.${vcc} ic.vcc`, `${supply}.${gnd} ic.gnd`, `${input} ic.1a`, "ic.1y ic.2a",
];

afterEach(() => {
  setLinearSystemBackendForTests(null);
});

describe("a board on its own USB supply, wired to nothing else", () => {
  const PINS: Record<Board, { d13: string; d7: string; vcc: string }> = {
    arduino_uno: { d13: "d13", d7: "d7", vcc: "5v" },
    arduino_nano: { d13: "d13", d7: "d7", vcc: "5v" },
    raspberry_pi_pico: { d13: "gp13", d7: "gp1", vcc: "3v3" },
  };
  const boardBesideBoard = (kind: Board, closed: 0 | 1 = 0): SimCircuit => {
    const { d13, d7, vcc } = PINS[kind];
    return circuit(
      [board("uno1"), board("uno2", kind), button("button", closed), inverter("ic")],
      `uno2.${d13} button.a`, ...inverterWires("uno2", vcc, "gnd", `uno2.${d7}`),
    );
  };

  for (const backend of ["dense", "sparse"] as const) {
    for (const h of [1e-3, 1e-6, 1e-8]) {
      it(`runs beside another Uno (${backend}, ${h} s steps)`, () => {
        setLinearSystemBackendForTests(backend);
        const engine = load(boardBesideBoard("arduino_uno"));
        expect(engine.lastConverged).toBe(true);
        stepAll(engine, 10, h);
      });
    }
  }

  it.each<Board>(["arduino_uno", "arduino_nano", "raspberry_pi_pico"])("reads 0 V at a second %s's own GND", (kind) => {
    for (const closed of [0, 1] as const) {
      const engine = load(boardBesideBoard(kind, closed));
      stepAll(engine, 5);
      expect(Math.abs(volts(engine, "uno2.gnd"))).toBeLessThan(1e-9);
    }
  });

  it("does not depend on the order the parts are listed in", () => {
    const forward = boardBesideBoard("arduino_uno");
    const backward = { ...forward, components: [...forward.components].reverse() };
    for (const loaded of [forward, backward]) {
      const engine = load(loaded);
      stepAll(engine, 5);
      expect(volts(engine, "uno2.5v") - volts(engine, "uno2.gnd")).toBeCloseTo(4.98117, 4);
    }
  });
});

/** Circuits whose second supply (and third) is joined to the first by nothing that conducts, with each one's return. */
const FLOATING: Record<string, { parts: Component[]; wires: string[]; returns: [ground: string, ...floating: string[]]; inside: string[][] }> = {
  "two boards that share a signal wire and no ground": {
    parts: [board("uno1"), board("uno2"), inverter("ic")],
    wires: ["uno1.d2 uno2.d2", ...inverterWires("uno2", "5v", "gnd", "uno2.d7")],
    returns: ["uno1.gnd", "uno2.gnd"],
    inside: [["uno2.5v", "ic.1y", "ic.2y"]],
  },
  "grounds joined through an open button": {
    parts: [board("uno1"), board("uno2"), button("ground", 0), inverter("ic")],
    wires: ["uno1.gnd ground.a", "ground.b uno2.gnd", ...inverterWires("uno2", "5v", "gnd", "uno2.d7")],
    returns: ["uno1.gnd", "uno2.gnd"],
    inside: [["uno2.5v", "ic.1y", "ic.2y"]],
  },
  "two boards that share a signal wire, neither wired to the first": {
    parts: [board("uno1"), board("uno3"), board("uno2"), inverter("ic")],
    wires: ["uno3.d2 uno2.d2", ...inverterWires("uno2", "5v", "gnd", "uno2.d7")],
    returns: ["uno3.gnd", "uno2.gnd"],
    inside: [["uno2.5v", "ic.1y", "ic.2y"]],
  },
  "two batteries and an inverter chain behind an open button": {
    parts: [battery("bat1"), battery("bat2"), button("input", 0), inverter("ic")],
    wires: [...inverterWires("bat2", "pos", "neg", "input.b"), "bat1.pos input.a", "ic.2y ic.3a", "ic.3y ic.4a"],
    returns: ["bat1.neg", "bat2.neg"],
    inside: [["bat2.pos", "ic.1y", "ic.2y", "ic.3y", "ic.4y"]],
  },
  "two floating supplies, one with a clock and one with a sine source": {
    parts: [
      battery("bat1"), battery("bat2"), battery("bat3", 9), button("b12", 0), button("b13", 0), button("input", 0),
      inverter("ic"), clock("clk"), resistor("load", 1000), capacitor("c", 1e-7),
      sine("gen"), resistor("r3", 1000), capacitor("c3", 1e-7), resistor("r4", 2000),
    ],
    wires: [
      ...inverterWires("bat2", "pos", "neg", "input.b"), "ic.2y ic.3a", "ic.3y ic.4a", "bat1.pos input.a",
      "bat1.neg b12.a", "b12.b bat2.neg", "clk.neg bat2.neg", "clk.pos load.a", "load.b c.a", "c.b bat2.neg",
      "bat1.neg b13.a", "b13.b bat3.neg", "bat3.pos r4.a", "r4.b c3.a", "gen.neg bat3.neg", "gen.pos r3.a", "r3.b c3.a", "c3.b bat3.neg",
    ],
    returns: ["bat1.neg", "bat2.neg", "bat3.neg"],
    inside: [["bat2.pos", "clk.pos", "ic.1y", "ic.4y", "load.b"], ["bat3.pos", "gen.pos", "c3.a"]],
  },
};

describe("a supply joined to the circuit's ground only by paths that do not conduct", () => {
  for (const [name, { parts, wires, returns: [ground, ...floating], inside }] of Object.entries(FLOATING)) {
    const tied = (ohms: number): SimCircuit => circuit(
      [...parts, ...floating.map((_, i) => resistor(`tie${i}`, ohms))],
      ...wires, ...floating.flatMap((pin, i) => [`${ground} tie${i}.a`, `tie${i}.b ${pin}`]),
    );

    it(`runs with ${name}, from 0 V`, () => {
      for (const h of [1e-3, 1e-5, 1e-8]) {
        const engine = load(circuit(parts, ...wires));
        expect(engine.lastConverged).toBe(true);
        expect(heldReturns(engine).size).toBeGreaterThan(0);
        for (const volt of heldReturns(engine).values()) expect(volt).toBe(0);
        stepAll(engine, 10, h);
      }
    });

    // One tie per floating supply closes no loop, so it carries no steady
    // current whatever its resistance: every value is a valid reference. The
    // 1 TΩ one conducts no more than a node shunt does.
    it.each([1e3, 1e6, 1e12])(`gives ${name} the voltages it has with the grounds tied through %s ohm`, (ohms) => {
      const engine = load(circuit(parts, ...wires));
      const reference = load(tied(ohms));
      stepAll(engine, 60, 5e-5, () => {
        reference.step(5e-5);
        expect(reference.lastConverged).toBe(true);
        floating.forEach((pin, i) => {
          for (const probe of inside[i]!) {
            const own = volts(engine, probe) - volts(engine, pin);
            expect(own).toBeCloseTo(volts(reference, probe) - volts(reference, pin), 6);
          }
        });
      });
    });
  }
});

describe("a held supply whose path to ground begins to conduct", () => {
  // The grounds' button, and a second one that would stack bat2 on bat1.
  const joined = (options: { ground?: 0 | 1; stack?: 0 | 1 }): SimCircuit => circuit(
    [
      battery("bat1"), battery("bat2"), button("ground", options.ground ?? 0), button("stack", options.stack ?? 0),
      button("input", 0), inverter("ic"), resistor("r", 1000), resistor("rs", 1000), capacitor("c", 1e-7),
    ],
    ...inverterWires("bat2", "pos", "neg", "input.b"), "bat1.pos input.a",
    "bat1.neg ground.a", "ground.b bat2.neg", "bat1.pos rs.a", "rs.b stack.a", "stack.b bat2.neg",
    "ic.2y r.a", "r.b c.a", "c.b bat1.neg",
  );
  const PROBES = ["bat1.pos", "bat2.neg", "bat2.pos", "ic.1y", "ic.2y", "r.b"];

  it.each([
    ["the grounds' button closes", { ground: 1 }],
    ["a button puts it on the first battery's positive", { stack: 1 }],
  ] as const)("is let go when %s, and ends where a circuit joined from the start does", (_name, closed) => {
    const engine = load(joined({}));
    stepAll(engine, 20);
    engine.load(joined(closed));
    const fromStart = load(joined(closed));
    // r and c settle with a 0.1 ms time constant.
    stepAll(engine, 200);
    stepAll(fromStart, 200);
    for (const pin of PROBES) expect(volts(engine, pin), pin).toBeCloseTo(volts(fromStart, pin), 6);
  });

  it("is let go when a relay stacks it on the first battery within one run", () => {
    const relayed = circuit(
      [
        battery("bat1"), battery("bat2"), button("input", 0), inverter("ic"), clock("clk", 20, 0.01), resistor("rs", 1000),
        relay("relay"),
      ],
      ...inverterWires("bat2", "pos", "neg", "input.b"), "ic.2y ic.3a", "ic.3y ic.4a", "bat1.pos input.a",
      "clk.neg bat1.neg", "clk.pos relay.coil_a", "relay.coil_b bat1.neg", "bat1.pos rs.a", "rs.b relay.com", "relay.no bat2.neg",
    );
    const engine = load(relayed);
    let floating = 0;
    let stacked = 0;
    // The coil is driven from 10 ms to 35 ms, then again from 60 ms.
    stepAll(engine, 1000, 1e-4, (i) => {
      expect(volts(engine, "bat2.pos") - volts(engine, "bat2.neg")).toBeCloseTo(5, 6);
      if (i < 95) {
        expect(heldReturns(engine).size).toBe(1);
        expect(volts(engine, "bat2.neg")).toBeCloseTo(0, 6);
        floating++;
      } else if ((i > 150 && i < 345) || (i > 650 && i < 845)) {
        // The contact carries no current: there is no way back to bat1.
        expect(heldReturns(engine).size).toBe(0);
        expect(volts(engine, "bat2.neg")).toBeCloseTo(volts(engine, "bat1.pos"), 5);
        stacked++;
      }
    });
    expect(floating).toBe(95);
    expect(stacked).toBe(388);
  });

  it("is never held against a current through capacitors", () => {
    // clk drives r2 on bat2's side through c1; the way back is c2 between
    // the grounds. The gates draw nothing from it, so the same circuit
    // without them, which is linear and has nothing to hold, is the answer.
    const coupled = (gates: boolean): SimCircuit => circuit(
      [
        battery("bat1"), battery("bat2"), clock("clk"), capacitor("c1", 1e-7), capacitor("c2", 2.2e-7), resistor("r2", 1000),
        ...(gates ? [button("input", 0), inverter("ic")] : []),
      ],
      "clk.neg bat1.neg", "clk.pos c1.a", "c1.b r2.a", "r2.b bat2.neg", "c2.a bat2.neg", "c2.b bat1.neg",
      ...(gates ? [...inverterWires("bat2", "pos", "neg", "input.b"), "bat1.pos input.a", "ic.2y ic.3a", "ic.3y ic.4a"] : []),
    );
    const engine = load(coupled(true));
    const held = load(coupled(true));
    const linear = load(coupled(false));
    // Start one of them held, as if its supply had floated until now.
    const row = held.netRow(held.getNetIdForPin("bat2", "neg")!)!;
    held.restoreState({ ...held.saveState(), heldReturns: new Map([[row, volts(held, "bat2.neg")]]) });
    expect(heldReturns(held).size).toBe(1);
    let swing = 0;
    for (let i = 0; i < 300; i++) {
      for (const each of [engine, held, linear]) {
        each.step(2e-5);
        expect(each.lastConverged).toBe(true);
      }
      for (const pin of ["c1.b", "bat2.neg", "bat2.pos"]) {
        expect(volts(engine, pin)).toBeCloseTo(volts(linear, pin), 6);
        expect(volts(held, pin)).toBeCloseTo(volts(linear, pin), 6);
      }
      swing = Math.max(swing, Math.abs(volts(linear, "bat2.neg")));
    }
    expect(swing).toBeGreaterThan(1);
  });

  it("is let go alone: another supply that still floats stays where it was held", () => {
    const chain = (supply: string, ic: string, input: string): string[] => [
      `${supply}.pos ${ic}.vcc`, `${supply}.neg ${ic}.gnd`, `bat1.pos ${input}.a`, `${input}.b ${ic}.1a`,
      `${ic}.1y ${ic}.2a`, `${ic}.2y ${ic}.3a`, `${ic}.3y ${ic}.4a`,
    ];
    const engine = load(circuit(
      [
        battery("bat1"), battery("bat2"), battery("bat3"), button("in2", 0), button("in3", 0), inverter("ic2"), inverter("ic3"),
        resistor("rs", 1000), clock("clk", 20, 0.002), relay("relay"),
      ],
      ...chain("bat2", "ic2", "in2"), ...chain("bat3", "ic3", "in3"), "clk.neg bat1.neg", "clk.pos relay.coil_a",
      "relay.coil_b bat1.neg", "bat1.pos rs.a", "rs.b relay.com", "relay.no bat3.neg",
    ));
    expect(heldReturns(engine).size).toBe(2);
    stepAll(engine, 100, 1e-4, () => expect(volts(engine, "bat2.neg")).toBeCloseTo(0, 9));
    expect(heldReturns(engine).size).toBe(1);
    expect(volts(engine, "bat3.neg")).toBeCloseTo(5, 5);
  });

  it.each([["rises", 0, 1], ["falls", 180, -1]] as const)("is let go by a slow capacitor's current, however large the rest of the circuit is, as the voltage %s", (_name, phase, sign) => {
    // A relay joins bat2's return to the middle of a 1 nF / 1 nF divider on a
    // 0.02 Hz sine, which moves it by 2.5 V at some 0.3 nA. The spare parts
    // hang their node shunts, 1 nA in all, on bat1.
    const spare = Array.from({ length: 200 }, (_, i) => resistor(`spare${i}`, 1000));
    const divided = (gates: boolean): SimCircuit => circuit(
      [
        battery("bat1"), battery("bat2"), sine("gen", 0.02, 5, phase), capacitor("c1", 1e-9), capacitor("c2", 1e-9),
        clock("clk", 0.01, 0.015), relay("relay"), ...spare, ...(gates ? [button("input", 0), inverter("ic")] : []),
      ],
      "gen.neg bat1.neg", "gen.pos c1.a", "c1.b c2.a", "c2.b bat1.neg", "c1.b relay.com", "relay.no bat2.neg",
      "clk.neg bat1.neg", "clk.pos relay.coil_a", "relay.coil_b bat1.neg", ...spare.map(({ id }) => `bat1.pos ${id}.a`),
      ...(gates ? [...inverterWires("bat2", "pos", "neg", "input.b"), "bat1.pos input.a", "ic.2y ic.3a", "ic.3y ic.4a"] : []),
    );
    const engine = load(divided(true));
    // Without the gates the circuit is linear and nothing is ever held.
    const linear = load(divided(false));
    expect(heldReturns(engine).size).toBe(1);
    for (let i = 0; i < 313; i++) {
      engine.step(4e-2);
      linear.step(4e-2);
      expect(engine.lastConverged).toBe(true);
    }
    // The gates' own nodes add their shunts to bat2's, hence the tolerance.
    expect(volts(linear, "bat2.neg") * sign).toBeGreaterThan(2);
    expect(Math.abs(volts(engine, "bat2.neg") - volts(linear, "bat2.neg"))).toBeLessThan(0.4);
  });

  it("replays exactly from a snapshot taken before it was let go", () => {
    const { parts, wires } = FLOATING["two floating supplies, one with a clock and one with a sine source"]!;
    // Loose until 1 ms, then on bat1's positive through a relay.
    const engine = load(circuit(
      [...parts, relay("relay"), clock("coil", 20, 0.001), resistor("rs", 1000)],
      ...wires, "coil.neg bat1.neg", "coil.pos relay.coil_a", "relay.coil_b bat1.neg", "bat1.pos rs.a", "rs.b relay.com", "relay.no bat2.neg",
    ));
    stepAll(engine, 7);
    expect(heldReturns(engine).size).toBe(2);
    const snapshot = engine.saveState();
    const trace = (): number[][] => {
      const seen: number[][] = [];
      stepAll(engine, 25, 1e-4, () => seen.push(Object.values(engine.getNetV())));
      return seen;
    };
    const once = trace();
    expect(heldReturns(engine).size).toBe(1);
    engine.restoreState(snapshot);
    expect(heldReturns(engine).size).toBe(2);
    const again = trace();
    // The sparse solver's pivot history is not part of a snapshot, so its last bits may differ.
    again.forEach((nets, i) => nets.forEach((v, k) => expect(v).toBeCloseTo(once[i]![k]!, 9)));
  });

  it("stays held through the rounding of a large capacitor's currents at the hosts' shortest step", () => {
    const { parts, wires } = FLOATING["two batteries and an inverter chain behind an open button"]!;
    const engine = load(circuit([...parts, capacitor("bulk", 1e-3)], ...wires, "bulk.a bat2.pos", "bulk.b bat2.neg"));
    expect(engine.lastConverged).toBe(true);
    stepAll(engine, 20, 1e-8);
    stepAll(engine, 40, 1e-3);
    stepAll(engine, 40, 1e-8);
    expect(volts(engine, "bat2.neg")).toBeCloseTo(0, 9);
  });

  it("stays held after a step that fails", () => {
    const { parts, wires } = FLOATING["two batteries and an inverter chain behind an open button"]!;
    const engine = load(circuit(parts, ...wires));
    const before = heldReturns(engine);
    expect(before.size).toBe(1);
    const inner = engine as unknown as { _runNewton: (h: number, x: Float64Array) => { converged: boolean } };
    const runNewton = inner._runNewton;
    inner._runNewton = function (h, x) {
      return { ...runNewton.call(this, h, x), converged: false };
    };
    engine.step(1e-4);
    inner._runNewton = runNewton;
    expect(engine.lastConverged).toBe(false);
    expect(heldReturns(engine)).toBe(before);
    stepAll(engine, 5);
  });

  it("does not outlive the voltages it was held at", () => {
    const { parts, wires } = FLOATING["two boards that share a signal wire and no ground"]!;
    const loaded = circuit(parts, ...wires);
    const engine = load(loaded);
    const at0V = engine.saveState();
    const row = engine.netRow(engine.getNetIdForPin("uno2", "gnd")!)!;
    const holdAt3V = (): void => {
      engine.restoreState({ ...at0V, heldReturns: new Map([[row, 3]]) });
      stepAll(engine, 3);
      expect(volts(engine, "uno2.gnd")).toBeCloseTo(3, 9);
    };
    // A snapshot from before holds existed, or of a circuit with other rows.
    const { heldReturns: _, ...older } = at0V;
    for (const snapshot of [older, { ...at0V, heldReturns: new Map([[row + 1, 1]]) }]) {
      holdAt3V();
      engine.restoreState(snapshot);
      expect(heldReturns(engine).size).toBe(0);
      stepAll(engine, 3);
      expect(volts(engine, "uno2.gnd")).toBeLessThan(1);
    }
    holdAt3V();
    engine.load(loaded);
    stepAll(engine, 3);
    expect(volts(engine, "uno2.gnd")).toBeLessThan(1);
  });
});
