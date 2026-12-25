/**
 * A chip on a wire with a capacitor counts each edge that gets through it once, and none that does not.
 *
 * The edges a board drives are replayed to the chips on its pins at the moment it drove them, whatever the wire then
 * does. With a capacitor on a 74HC74's CLK the replay toggled it, the next solves showed the wire still low, and when
 * they showed it rise the same edge toggled it again. Here the solver finds those edges, where the wire crosses the
 * chip's threshold.
 */
import { avrRunningEngine } from "../../helpers/avr-running-engine.js";
import { describe, expect, it } from "vitest";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { ScriptedMcu } from "./pin-read-programs.js";
import {
  chipParts, counter, duration, edge, held, onAdaptiveSteps, onUno, pulses, toggle, unoCircuit, wire, type Chip, type Edge,
} from "./uno-chips.js";

const STEPS = [100e-6, 13e-6, 1e-6];

const capacitor = (on: string, capacitance: number): Chip => ({ id: "cap", kind: "capacitor", in: { a: on }, params: { capacitance } });
/** `n` pulses that stay high, and then low, for so long. */
const wide = (pin: number, n: number, us: number): Edge[] => Array.from({ length: n }, () => [edge(pin, 1, us), edge(pin, 0, us)]).flat();

/** The chips hold `want` in fixed steps, with their parts in either order, and in a host's own steps. */
function check(chips: Chip[], edges: Edge[], want: Record<string, Record<string, unknown>>, steps = STEPS, label = ""): void {
  const matches = (engine: SimEngine, how: string) => expect.soft(held(engine, chips), `${label} ${how}`).toMatchObject(want);
  for (const h of steps) {
    matches(onUno(chips, edges, h), `stepping ${h * 1e6} us`);
    matches(onUno([...chips].reverse(), edges, h), `reversed, stepping ${h * 1e6} us`);
  }
  matches(onAdaptiveSteps(unoCircuit(chips, edges), duration(edges) + 1e-3), "adaptive steps");
}

describe("a chip clocked by a wire with a capacitor", () => {
  for (const [name, farads] of [["10 pF", 10e-12], ["100 pF", 100e-12], ["1 nF", 1e-9], ["10 nF", 10e-9], ["100 nF", 100e-9], ["1 uF", 1e-6]] as const) {
    it(`toggles once for each pulse through ${name}`, () => {
      for (const n of [1, 2, 3]) check([toggle("f", "p0"), capacitor("p0", farads)], wide(0, n, 300), { f: { q1: n % 2 } }, STEPS, `${n} pulses,`);
    });
  }

  it("does not see pulses the capacitor swallows", () => {
    // 100 uF takes milliseconds to charge from a pin, and a pulse of two instructions leaves 100 nF where it was.
    check([counter("u", { "/load": "1" }), capacitor("p0", 100e-6)], wide(0, 3, 300), { u: { count: 0 } });
    check([counter("u", { "/load": "1" }), capacitor("p0", 100e-9)], pulses(0, 5, 20), { u: { count: 0 } });
  });

  it("counts pulses shorter than a step", () => {
    check([counter("u", { "/load": "1" }), capacitor("p0", 100e-12)], pulses(0, 13, 3), { u: { count: 13 } });
    check([counter("u", { "/load": "1" }), capacitor("p0", 10e-9)], wide(0, 13, 5), { u: { count: 13 } });
  });

  it("counts every pulse of more than a step's share of solves places", () => {
    const n = 1003;
    check([counter("u", { "/load": "1" }), capacitor("p0", 100e-12)], pulses(0, n), { u: { count: n % 16 } }, [100e-6, 13e-6]);
  });

  it("counts through a resistor that charges the capacitor", () => {
    const filtered = (farads: number): Chip[] => [
      { id: "r", kind: "resistor", in: { a: "p0", b: "u.clk" }, params: { resistance: 10e3 } },
      counter("u", { clk: "r.b", "/load": "1" }), capacitor("r.b", farads),
    ];
    check(filtered(1e-9), wide(0, 5, 40), { u: { count: 5 } });
    check(filtered(100e-9), wide(0, 5, 40), { u: { count: 0 } });
  });

  for (const farads of [100e-12, 10e-9, 1e-6]) {
    it(`toggles once for each rise of a 74LS161 output with ${farads * 1e9} nF on it`, () => {
      check([counter("u", { a: "1" }), toggle("f", "u.qa"), capacitor("u.qa", farads)], wide(0, 1, 400), { u: { count: 1 }, f: { q1: 1 } });
      check([counter("u", { "/load": "1" }), toggle("f", "u.qa"), capacitor("u.qa", farads)], wide(0, 5, 400), { u: { count: 5 }, f: { q1: 1 } });
    });
  }

  it("clocks the second half of a 74HC74 from the first once", () => {
    const chip = toggle("f", "p0", { clk2: "f.q1", d2: "f.q2_n" });
    check([chip, capacitor("f.q1", 10e-9)], wide(0, 5, 60), { f: { q1: 1, q2: 1 } });
  });

  it("counts on a wire that also drives a transistor with a gate charge", () => {
    check([counter("u", { "/load": "1" }), { id: "q", kind: "nmos", in: { g: "p0" }, params: {} }], [...wide(0, 3, 300), ...pulses(0, 6, 3)], { u: { count: 9 } });
  });

  it("counts beside a comparator in a feedback loop that the count sets and that clocks a chip of its own", () => {
    // The loop changes its mind at every solve, so what it clocks has no one answer. It is not to disturb the others.
    const resistor = (id: string, a: string, b: string, resistance: number): Chip => ({ id, kind: "resistor", in: { a, b }, params: { resistance } });
    const loop: Chip[] = [
      { id: "k", kind: "lm393", in: { 2: "q.e", 3: "set.b", 5: "1", 8: "1" } },
      { id: "q", kind: "bjt_npn", in: { b: "k.1", c: "limit.b", e: "load.a" }, params: { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1 } },
      resistor("set", "u.qa", "k.3", 10e3), resistor("bias", "k.3", "1", 10e3), resistor("pull", "1", "k.1", 4700),
      resistor("limit", "1", "q.c", 100), resistor("load", "q.e", "0", 470),
      { id: "hold", kind: "capacitor", in: { a: "q.e" }, params: { capacitance: 1e-6 } },
      { id: "slow", kind: "capacitor", in: { a: "k.1" }, params: { capacitance: 10e-9 } },
      counter("v", { clk: "k.1", "/load": "1" }),
    ];
    const chips = [
      counter("u", { "/load": "1" }), capacitor("p0", 100e-12), counter("w", { clk: "u.qb", "/load": "1" }),
      { ...capacitor("u.qb", 1e-9), id: "cap2" }, ...loop,
    ];
    check(chips, pulses(0, 37, 60), { u: { count: 37 % 16 }, w: { count: 9 } });
    expect(onUno(chips, pulses(0, 37, 60), 1e-3).electricalSolveCount).toBeLessThan(1000);
  });

  it("counts through a gate on to a wire with a capacitor", () => {
    check(
      [{ id: "g", kind: "74ls04", in: { "1a": "p0" } }, counter("u", { clk: "g.1y", "/load": "1", "/clr": "p1" }), capacitor("g.1y", 1e-9)],
      [edge(1, 1, 200), ...wide(0, 6, 20)], { u: { count: 6 } },
    );
  });
});

describe("a chip clocked by a wire with a capacitor, in trapezoidal mode", () => {
  // The first solve after an edge is 1 ns long. The rule took the charging current in it on into the longer ones, and the
  // wire swung between about 0 and 10 V until the next edge.
  const trapezoidal = (chips: Chip[], edges: Edge[]): SimEngine => {
    const engine = avrRunningEngine();
    engine.load(unoCircuit(chips, edges));
    engine.setIntegrationMethod("trap");
    return engine;
  };
  const wirings: Array<[string, Chip[]]> = [
    ...[100e-12, 1e-9, 10e-9, 100e-9].map((farads): [string, Chip[]] => [`${farads * 1e9} nF`, [counter("u", { "/load": "1" }), capacitor("p0", farads)]]),
    ["1k and 1 nF", [
      { id: "r", kind: "resistor", in: { a: "p0", b: "u.clk" }, params: { resistance: 1e3 } }, counter("u", { clk: "r.b", "/load": "1" }), capacitor("r.b", 1e-9),
    ]],
  ];
  for (const [name, chips] of wirings) {
    it(`counts each pulse through ${name} once`, () => {
      for (const us of [5, 50, 300]) {
        const edges = wide(0, 14, us);
        for (const h of [1e-3, ...STEPS]) {
          const engine = trapezoidal(chips, edges);
          for (let i = 0, steps = Math.ceil(duration(edges) / h) + 12; i < steps; i++) engine.step(h);
          expect.soft(engine.getIcState("u"), `${us} us pulses, stepping ${h * 1e6} us`).toMatchObject({ count: 14 });
        }
      }
    });
  }

  it("counts pulses that begin or end where a step does once", () => {
    // UNJUDGED2: the board runs uno-chips' generated program, real AVR code, not a scripted board in classic's engine.
    // In it a pulse's half is sbi (2 cycles) and the wait (ldi, ldi, then sbiw/brne loops: 4 * loops + 1 cycles), so
    // 399 loops make a half of 1599 cycles, one short of a 100 us step: over 28 halves the edges walk across the step
    // boundaries cycle by cycle. The lead-in (cbi, its wait, after the ldi/out of DDRB) puts the first rise at
    // 4 * lead + 7 cycles, `off` cycles from the end of the fifth step. Reference: 14 pulses of 100 us through
    // 1k and 1 nF (tau 1 us) each cross the 74LS161's clock threshold once, so the count is 14.
    const h = 100e-6;
    for (const off of [-13, -5, -1, 3]) {
      const lead = (5 * h * 16e6 - 7 + off) / 4;
      const edges = [edge(0, 0, lead / 4), ...Array.from({ length: 14 }, () => [edge(0, 1, 399 / 4), edge(0, 0, 399 / 4)]).flat()];
      const engine = trapezoidal(wirings.at(-1)![1], edges);
      for (let i = 0; i < 40; i++) engine.step(h);
      expect.soft(engine.getIcState("u"), `${off} cycles off a step`).toMatchObject({ count: 14 });
    }
  });
});

describe("a chip with a capacitor on another of its inputs", () => {
  const shift = (over: Record<string, string> = {}): Chip =>
    ({ id: "s", kind: "74hc595", in: { srclk: "p0", rclk: "p1", ser: "p2", "/srclr": "1", ...over } });
  /** Shifts the bits of `byte` in, high bit first, waiting `us` between each bit and its clock. */
  const shiftOut = (byte: number, us: number): Edge[] =>
    Array.from({ length: 8 }, (_, i) => [edge(2, ((byte >> (7 - i)) & 1) as 0 | 1, us), ...pulses(0, 1, 1)]).flat();

  it("shifts in the bit a data wire has reached by each clock", () => {
    check([shift(), capacitor("p2", 1e-9)], [...shiftOut(0xb2, 2), ...pulses(1, 1)], { s: { shift: 0xb2, latch: 0xb2 } });
    // The clock follows each bit within two instructions, long before 100 nF has it: each clock takes the bit before.
    check([shift(), capacitor("p2", 100e-9)], [...shiftOut(0xb2, 0).map((e) => ({ ...e, waitUs: e.pin === 0 && e.level === 0 ? 40 : 0 })), ...pulses(1, 1)], { s: { latch: 0x59 } });
  });

  it("takes the bit a data wire has reached when one port write moves the clock and another pin", () => {
    // D8 has nothing on it. Its change is reported before the clock's, and had the clock's edge replayed ahead of its time.
    const bits = Array.from({ length: 8 }, (_, i) => ((0xb2 >> (7 - i)) & 1) as 0 | 1);
    const edges = bits.flatMap((bit): Edge[] => [edge(2, bit, 10), { ...edge(1, 1, 10), also: { pin: 0, level: 1 } }, { ...edge(1, 0, 10), also: { pin: 0, level: 0 } }]);
    for (const farads of [100e-12, 10e-9]) {
      check([shift({ srclk: "p1", rclk: "p3" }), capacitor("p2", farads)], [...edges, ...pulses(3, 1, 5)], { s: { latch: 0xb2 } });
    }
  });

  it("keeps the order of a clock with a capacitor and one without", () => {
    check([shift(), capacitor("p0", 1e-9)], [edge(2, 1, 2), ...wide(0, 3, 2), ...pulses(1, 1, 2), ...wide(0, 2, 2)], { s: { shift: 0x1f, latch: 0x07 } });
  });

  it("clears once a slow /CLR has fallen", () => {
    check([counter("u", { "/load": "1", "/clr": "p1" }), capacitor("p1", 100e-9)],
      [edge(1, 1, 60), ...pulses(0, 5, 2), edge(1, 0), ...pulses(0, 1, 60), edge(1, 1, 60), ...pulses(0, 3, 2)], { u: { count: 3 } });
  });
});

describe("a clock wire with a capacitor beside a board that is out of solves", () => {
  it("counts every pulse", () => {
    const clocked = [counter("u", { clk: "p0", "/load": "1" }), capacitor("p0", 100e-12)];
    const { components, wires } = chipParts(clocked, (name) => name === "0" ? ["one", "gnd"] : name === "1" ? ["one", "5v"] : ["one", "d8"]);
    const boards = ["one", "two"].map((id) => ({ id, kind: "arduino_uno", pins: cloneArduinoUnoPins().map((pin) => ({ id: pin.id })), params: { vcc: 5, usb_power: 1 } }));
    const part = (id: string, kind: string, params: Record<string, number>) => ({ id, kind, pins: [{ id: "a" }, { id: "b" }], params });
    // The second board follows a slow line of its own, D2 to D3, with 1003 pulses of the first's in between.
    const circuit: SimCircuit = {
      components: [...boards, ...components, part("r", "resistor", { resistance: 10e3 }), part("slow", "capacitor", { capacitance: 10e-9 })],
      wires: [
        ...wires, wire("one", "gnd", "two", "gnd"), wire("two", "d2", "r", "a"), wire("r", "b", "two", "d3"),
        wire("slow", "a", "two", "d3"), wire("slow", "b", "two", "gnd"),
      ],
    };
    const [pulseCount, periodS] = [1003, 0.5e-6];
    const drive = (t: number, pin: string, high: boolean) => ({ t, do: "drive", pin, state: high ? "out-high" : "out-low" }) as const;
    const endS = 1.1e-3 + pulseCount * periodS;
    const clock = [drive(1e-7, "d8", false), ...Array.from({ length: pulseCount }, (_, i) => {
      const at = 1.1e-3 + i * periodS;
      return [drive(at, "d8", true), drive(at + periodS / 2, "d8", false)];
    }).flat()];
    const reader = [drive(1e-7, "d2", false), ...Array.from({ length: Math.round((endS - 1e-3) / 1e-4) }, (_, i) => {
      const at = 1e-3 + i * 1e-4;
      return [drive(at, "d2", i % 2 === 0), { t: at + 1e-5, do: "read", pin: "d3", kind: "rc" } as const, { t: at + 5e-5, do: "read", pin: "d3", kind: "rc" } as const];
    }).flat()];
    for (const h of [1e-3, 100e-6, 13e-6]) {
      const engine = new SimEngine();
      engine.load(circuit);
      const { arduinos } = (engine as unknown as { state: { arduinos: Map<string, ScriptedMcu> } }).state;
      arduinos.set("one", new ScriptedMcu(clock, true));
      arduinos.set("two", new ScriptedMcu(reader, true));
      for (let i = 0, steps = Math.ceil(endS / h) + 5; i < steps; i++) engine.step(h);
      expect(engine.getIcState("u"), `stepping ${h * 1e6} us`).toMatchObject({ count: pulseCount % 16 });
    }
  });
});

describe("a chip clocked by a plain wire", () => {
  /** The chips' circuit on 5 V from `supply`, whose own parts and wires `extra` adds. */
  const supplied = (supply: [string, string], extra: SimCircuit, chips: Chip[], edges: Edge[]): SimCircuit => {
    const { components, wires } = unoCircuit(chips, edges);
    const moved = wires.map((w) => w.from_component === "uno" && w.from_pin === "5v" ? { ...w, from_component: supply[0], from_pin: supply[1] } : w);
    return { components: [...components, ...extra.components], wires: [...moved, ...extra.wires] };
  };
  const part = (id: string, kind: string, pins: string[], params: Record<string, number>) => ({ id, kind, pins: pins.map((pin) => ({ id: pin })), params });
  const decoupling = (id: string, pin: string): SimCircuit => ({
    components: [part("decoupling", "capacitor", ["a", "b"], { capacitance: 10e-6 })],
    wires: [wire(id, pin, "decoupling", "a"), wire("uno", "gnd", "decoupling", "b")],
  });
  const supplies: Record<string, { from: [string, string]; extra: SimCircuit }> = {
    "a bench supply": { from: ["psu", "pos"], extra: { components: [part("psu", "bench_psu", ["pos", "neg"], { voltage: 5, iLimit: 1 })], wires: [wire("uno", "gnd", "psu", "neg")] } },
    "a battery": { from: ["psu", "pos"], extra: { components: [part("psu", "battery_pack", ["pos", "neg"], { voltage: 5 })], wires: [wire("uno", "gnd", "psu", "neg")] } },
    "a regulator": {
      from: ["reg", "out"],
      extra: {
        components: [part("raw", "voltage_source", ["pos", "neg"], { voltage: 9 }), part("reg", "linear_reg", ["in", "gnd", "out"], { vout: 5 }), ...decoupling("reg", "out").components],
        wires: [wire("raw", "pos", "reg", "in"), wire("uno", "gnd", "reg", "gnd"), wire("uno", "gnd", "raw", "neg"), ...decoupling("reg", "out").wires],
      },
    },
    "the board, with a decoupling capacitor": { from: ["uno", "5v"], extra: decoupling("uno", "5v") },
  };
  // Long enough after the board starts for its program to be left alone.
  const edges = [...Array.from({ length: 11 }, () => edge(3, 0, 10000)), ...pulses(0, 203, 50)];
  const run = (circuit: SimCircuit): SimEngine => {
    const engine = avrRunningEngine();
    engine.load(circuit);
    for (let i = 0, steps = Math.ceil(duration(edges) / 1e-3) + 2; i < steps; i++) engine.step(1e-3);
    return engine;
  };

  for (const [name, { from, extra }] of Object.entries(supplies)) {
    it(`costs no more solves on ${name}`, () => {
      const chips = [counter("u", { "/load": "1" })];
      const engine = run(supplied(from, extra, chips, edges));
      expect(held(engine, chips)).toMatchObject({ u: { count: 203 % 16 } });
      expect(engine.electricalSolveCount).toBeLessThanOrEqual(run(unoCircuit(chips, edges)).electricalSolveCount + 50);
    });
  }

  it("costs no more solves with a power-on reset capacitor on /CLR", () => {
    const reset: Chip[] = [
      { id: "r", kind: "resistor", in: { a: "1", b: "u./clr" }, params: { resistance: 10e3 } },
      counter("u", { "/load": "1", "/clr": "r.b" }), capacitor("r.b", 100e-9),
    ];
    const engine = run(unoCircuit(reset, edges));
    expect(held(engine, reset)).toMatchObject({ u: { count: 203 % 16 } });
    expect(engine.electricalSolveCount).toBeLessThanOrEqual(run(unoCircuit([counter("u", { "/load": "1" })], edges)).electricalSolveCount + 50);
  });
});
