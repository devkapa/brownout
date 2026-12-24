/**
 * Gates wired in a loop with nothing but their own delay in it: latches, ring
 * oscillators, an inverter wired to itself.
 *
 * On 0.9.0 most of these never started. A gate output has no remembered level until
 * its first solved step, and until then its stamp followed the Newton iterate,
 * so every gate of the loop switched on every iterate and no step converged at
 * any size: a 74LS00 SR latch with its pull-ups, the first one a student
 * builds, held the clock at 0. A latch whose two inputs were released together
 * did start, but its gates then switched in step at their 20 ns delay for
 * ever, and so did a ring that was gated on.
 */
import { passAvrStartUp } from "../../helpers/avr-running-engine.js";
import { describe, expect, it } from "vitest";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { HeadlessRunner } from "../../../src/host/headless.js";
import { freeRunningLevel, relaxGateLoops, shortestGateLoops } from "../../../src/sim/engine/gate-loops.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];
type Link = readonly [from: string, to: string];

const PINS: Record<string, string> = {
  battery_pack: "pos neg",
  voltage_source: "pos neg",
  resistor: "a b",
  capacitor: "a b",
  switch: "a b",
  push_button: "a b",
  "74ls00": "1a 1b 1y 2a 2b 2y gnd 3y 3a 3b 4y 4a 4b vcc",
  "74ls32": "1a 1b 1y 2a 2b 2y gnd 3y 3a 3b 4y 4a 4b vcc",
  "74ls04": "1a 1y 2a 2y 3a 3y gnd 4y 4a 5y 5a 6y 6a vcc",
  "74hc14": "1a 1y 2a 2y 3a 3y gnd 4y 4a 5y 5a 6y 6a vcc",
  "74hc74": "clr1_n d1 clk1 pre1_n q1 q1_n gnd q2_n q2 pre2_n clk2 d2 clr2_n vcc",
  "74ls157": "sel 1a 1b 1y 2a 2b 2y gnd 3y 3b 3a 4y 4b 4a /oe vcc",
  bjt_npn: "c b e",
  pulse_gen: "pos neg",
  cd4017: "q5 q1 q0 q2 q6 q7 q3 gnd q8 q4 q9 co clkinh clk reset vcc",
};

function part(id: string, kind: string, params: Record<string, number | string> = {}): Component {
  const pins = kind === "arduino_uno" ? cloneArduinoUnoPins().map((pin) => pin.id) : PINS[kind]!.split(" ");
  return { id, kind, pins: pins.map((pin) => ({ id: pin })), params };
}

const ohms = (id: string, resistance: number): Component => part(id, "resistor", { resistance });

/** 5 V from `at`, for `width`; 0 V before and after. */
const pulse = (id: string, at: number, width = 1): Component =>
  part(id, "pulse_gen", { v1: 0, v2: 5, td: at, tr: 1e-8, tf: 1e-8, pw: width, per: 2 });

/** `components` on one ideal 5 V supply, `vcc`; every chip in them gets its power pins wired, to `supplies` if named there. */
function board(components: Component[], links: Link[], supplies: Record<string, string> = {}): SimCircuit {
  const chips = components.filter((comp) => comp.pins.some((pin) => pin.id === "vcc"));
  const power = chips.flatMap((chip): Link[] => [[supplies[chip.id] ?? "vcc.pos", `${chip.id}.vcc`], ["vcc.neg", `${chip.id}.gnd`]]);
  return {
    components: [part("vcc", "voltage_source", { voltage: 5 }), ...components],
    wires: [...links, ...power].map(([from, to]) => {
      const [fromComponent, fromPin] = from.split(".") as [string, string];
      const [toComponent, toPin] = to.split(".") as [string, string];
      return { from_component: fromComponent, from_pin: fromPin, to_component: toComponent, to_pin: toPin };
    }),
  };
}

const volts = (engine: SimEngine, pin: string): number => {
  const [componentId, pinId] = pin.split(".") as [string, string];
  const net = engine.nets.find((candidate) => candidate.pins.some(([c, p]) => c === componentId && p === pinId));
  if (!net) throw new Error(`no net at ${pin}`);
  return engine.getNetV()[net.id] ?? 0;
};
const bits = (engine: SimEngine, ...pins: string[]): string =>
  pins.map((pin) => (volts(engine, pin) > 4 ? "1" : volts(engine, pin) < 0.5 ? "0" : "?")).join("");

/** Switch or push button positions, as a host changes them: an edited circuit loaded over the running one. */
function press(engine: { load(circuit: SimCircuit): void }, circuit: SimCircuit, closed: Record<string, 0 | 1>): SimCircuit {
  const next = structuredClone(circuit);
  for (const [id, position] of Object.entries(closed)) {
    next.components.find((comp) => comp.id === id)!.params.closed = position;
  }
  engine.load(next);
  return next;
}

/** NAND latch: q is 1y, q̄ is 2y, inputs active-low with 10 kΩ pull-ups and a button each to ground. */
function nandLatch(set: 0 | 1 = 0, reset: 0 | 1 = 0): SimCircuit {
  return board(
    [
      part("u", "74ls00"), ohms("rs", 10e3), ohms("rr", 10e3),
      part("set", "push_button", { closed: set }), part("reset", "push_button", { closed: reset }),
    ],
    [
      ["u.1y", "u.2b"], ["u.2y", "u.1b"],
      ["vcc.pos", "rs.a"], ["rs.b", "u.1a"], ["set.a", "u.1a"], ["set.b", "vcc.neg"],
      ["vcc.pos", "rr.a"], ["rr.b", "u.2a"], ["reset.a", "u.2a"], ["reset.b", "vcc.neg"],
    ],
  );
}

/** NOR latch, each NOR an OR gate and an inverter of family `inverter`. Inputs active-high with pull-downs. */
function norLatch(inverter: string, set: 0 | 1 = 0, reset: 0 | 1 = 0): SimCircuit {
  return board(
    [
      part("or", "74ls32"), part("inv", inverter), ohms("rs", 10e3), ohms("rr", 10e3),
      part("set", "push_button", { closed: set }), part("reset", "push_button", { closed: reset }),
    ],
    [
      ["or.1y", "inv.1a"], ["or.2y", "inv.2a"], ["inv.1y", "or.2b"], ["inv.2y", "or.1b"],
      ["rs.a", "or.2a"], ["rs.b", "vcc.neg"], ["set.a", "or.2a"], ["set.b", "vcc.pos"],
      ["rr.a", "or.1a"], ["rr.b", "vcc.neg"], ["reset.a", "or.1a"], ["reset.b", "vcc.pos"],
    ],
  );
}

function ring(length: number, kind = "74ls04", extra: Component[] = [], links: Link[] = []): SimCircuit {
  return board([part("u", kind), ...extra], [
    ...Array.from({ length }, (_, i): Link => [`u.${i + 1}y`, `u.${((i + 1) % length) + 1}a`]),
    ...links,
  ]);
}

function start(circuit: SimCircuit, h: number, steps = 40): SimEngine {
  const engine = new SimEngine();
  engine.load(circuit);
  for (let i = 0; i < steps; i++) {
    engine.step(h);
    expect(engine.lastConverged).toBe(true);
  }
  expect(engine.simTime).toBeCloseTo(h * steps, 12);
  return engine;
}

/** Run as a host does, and fail if the clock did not get through or crawled. */
function runHost(runner: HeadlessRunner, durationS = 1e-3): void {
  const result = runner.run({ durationS, maxSteps: 2000 });
  expect(result).toMatchObject({ hitMinStep: false, hitStepCap: false });
}

const STEPS = [1e-3, 1e-5, 1e-8];

describe("latches settle on a side at power-up", () => {
  const latches: [string, SimCircuit, string, string][] = [
    ["74LS00 SR latch", nandLatch(), "u.1y", "u.2y"],
    ["74LS04 inverter pair", ring(2), "u.1y", "u.2y"],
    ["74HC14 inverter pair", ring(2, "74hc14"), "u.1y", "u.2y"],
    ["74LS04 and 74HC14 pair", board([part("a", "74ls04"), part("b", "74hc14")], [["a.1y", "b.1a"], ["b.1y", "a.1a"]]), "a.1y", "b.1y"],
    ["NOR latch, 74LS04", norLatch("74ls04"), "inv.1y", "inv.2y"],
    ["NOR latch, 74HC14", norLatch("74hc14"), "inv.1y", "inv.2y"],
    ["inverter pair through 1 kΩ", board(
      [part("u", "74ls04"), ohms("r1", 1e3), ohms("r2", 1e3)],
      [["u.1y", "r1.a"], ["r1.b", "u.2a"], ["u.2y", "r2.a"], ["r2.b", "u.1a"]],
    ), "u.1y", "u.2y"],
  ];
  for (const [name, circuit, q, qBar] of latches) {
    it(`${name}: complementary, held, and the same side at every step size`, () => {
      const sides = STEPS.map((h) => bits(start(circuit, h), q, qBar));
      expect(["10", "01"]).toContain(sides[0]);
      expect(sides).toEqual([sides[0], sides[0], sides[0]]);
      const runner = new HeadlessRunner();
      runner.load(circuit);
      runHost(runner);
      expect(bits(runner.engine, q, qBar)).toBe(sides[0]);
      expect(Object.keys(runner.engine.getWarnings())).toEqual([]);
    });
  }

  it("the first gate in the circuit's order comes up HIGH", () => {
    expect(bits(start(nandLatch(), 1e-3), "u.1y", "u.2y")).toBe("10");
    expect(bits(start(ring(2), 1e-3), "u.1y", "u.2y")).toBe("10");
  });

  it("a longer even ring settles whatever order its gates are wired in", () => {
    const order = [1, 4, 2, 6, 3, 5];
    const links = order.map((gate, i): Link => [`u.${gate}y`, `u.${order[(i + 1) % 6]}a`]);
    const engine = start(board([part("u", "74ls04")], links), 1e-3);
    const levels = order.map((gate) => bits(engine, `u.${gate}y`)).join("");
    expect(["101010", "010101"]).toContain(levels);
  });

  it("settles when its power is switched on mid-run, by an edit or by a stepped source", () => {
    const circuit = nandLatch();
    circuit.components.push(part("sw", "switch", { closed: 0 }));
    for (const wire of circuit.wires) {
      if (wire.from_component === "vcc" && wire.from_pin === "pos") Object.assign(wire, { from_component: "sw", from_pin: "b" });
    }
    circuit.wires.push({ from_component: "vcc", from_pin: "pos", to_component: "sw", to_pin: "a" });
    const runner = new HeadlessRunner();
    runner.load(circuit);
    runHost(runner);
    expect(bits(runner.engine, "u.1y", "u.2y")).toBe("00");
    press(runner, circuit, { sw: 1 });
    runHost(runner);
    expect(bits(runner.engine, "u.1y", "u.2y")).toBe("10");

    const stepped = nandLatch();
    Object.assign(stepped.components[0]!, {
      kind: "pulse_gen", pins: [{ id: "pos" }, { id: "neg" }],
      params: { v1: 0, v2: 5, td: 2e-4, tr: 1e-6, tf: 1e-6, pw: 1, per: 2 },
    });
    const later = new HeadlessRunner();
    later.load(stepped);
    runHost(later);
    expect(bits(later.engine, "u.1y", "u.2y")).toBe("10");
  });
});

describe("latches set, reset and hold", () => {
  for (const [name, latch, q, qBar] of [
    ["NAND", nandLatch, "u.1y", "u.2y"],
    ["NOR, 74LS04", (s: 0 | 1 = 0, r: 0 | 1 = 0) => norLatch("74ls04", s, r), "inv.1y", "inv.2y"],
    ["NOR, 74HC14", (s: 0 | 1 = 0, r: 0 | 1 = 0) => norLatch("74hc14", s, r), "inv.1y", "inv.2y"],
  ] as const) {
    it(`${name} latch, from power-up, over buttons`, () => {
      let circuit = latch();
      const runner = new HeadlessRunner();
      runner.load(circuit);
      runHost(runner);
      for (const [closed, expected] of [
        [{ reset: 1 }, "01"], [{ reset: 0 }, "01"], [{ set: 1 }, "10"], [{ set: 0 }, "10"],
        [{ set: 1 }, "10"], [{ set: 0 }, "10"], [{ reset: 1 }, "01"], [{ reset: 0 }, "01"],
      ] as [Record<string, 0 | 1>, string][]) {
        circuit = press(runner, circuit, closed);
        runHost(runner);
        expect([closed, bits(runner.engine, q, qBar)]).toEqual([closed, expected]);
      }
    });

    it(`${name} latch with both buttons released together falls to one side, the same at every step size`, () => {
      const sides = STEPS.map((h) => {
        const engine = start(latch(1, 1), h);
        const both = bits(engine, q, qBar);
        expect(both).toBe(name === "NAND" ? "11" : "00");
        press(engine, latch(1, 1), { set: 0, reset: 0 });
        for (let i = 0; i < 60; i++) engine.step(h);
        return bits(engine, q, qBar);
      });
      expect(["10", "01"]).toContain(sides[0]);
      expect(sides).toEqual([sides[0], sides[0], sides[0]]);
      const runner = new HeadlessRunner();
      runner.load(latch(1, 1));
      runHost(runner);
      press(runner, latch(1, 1), { set: 0, reset: 0 });
      runHost(runner);
      expect(bits(runner.engine, q, qBar)).toBe(sides[0]);
    });
  }

  it("holds what an Uno wrote to it", () => {
    // Inputs on D8 and D9, active-low. Idle, reset, idle, set, idle; about 1 ms each.
    const ldi = (value: number) => 0xe000 | ((value & 0xf0) << 4) | (value & 0x0f);
    const out = (io: number) => 0xb800 | ((io & 0x30) << 5) | (io & 0x0f) | (16 << 4);
    const wait = [0xe08e, 0xe09f, 0x9701, 0xf7f1]; // ldi r24; ldi r25; sbiw r24,1; brne .-4: 4 cycles x 3998
    const words = [ldi(3), out(0x05), ldi(3), out(0x04)];
    for (const portB of [3, 1, 3, 2, 3]) words.push(ldi(portB), out(0x05), ...wait);
    words.push(0xcfff);
    const bytes = words.flatMap((word) => [word & 0xff, word >> 8]);
    const lines: string[] = [];
    for (let at = 0; at < bytes.length; at += 16) {
      const data = bytes.slice(at, at + 16);
      const record = [data.length, at >> 8, at & 0xff, 0, ...data];
      const checksum = -record.reduce((sum, byte) => sum + byte, 0) & 0xff;
      lines.push(`:${[...record, checksum].map((byte) => byte.toString(16).padStart(2, "0")).join("")}`);
    }
    const uno = part("uno", "arduino_uno", { vcc: 5, usb_power: 1, hex: `${lines.join("\n")}\n:00000001FF\n` });
    const circuit = board([part("u", "74ls00")], [
      ["u.1y", "u.2b"], ["u.2y", "u.1b"], ["uno.d8", "u.1a"], ["uno.d9", "u.2a"], ["uno.gnd", "vcc.neg"],
    ]);
    circuit.components.push(uno);
    const runner = new HeadlessRunner();
    runner.load(circuit);
    passAvrStartUp(runner.engine);
    const states: string[] = [];
    runner.run({
      durationS: 7e-3,
      onSample: () => {
        const now = bits(runner.engine, "u.1a", "u.2a", "u.1y", "u.2y");
        if (states.at(-1) !== now) states.push(now);
      },
    });
    const settled = states.filter((state) => !state.includes("?"));
    expect(settled.slice(settled.indexOf("1001"))).toEqual(["1001", "1101", "0101", "0111", "0110", "1110"]);
  });

  it("a D flip-flop built from six NAND gates stores D on the rising clock edge", () => {
    // The 7474's own circuit: S̄ = NAND(NAND(D, R̄), clk, ...) needs 3-input gates, so this is the
    // master-slave form: two gated latches, four gates each, the slave's enable inverted.
    const at = (chip: string, gate: number, pin: string) => `${chip}.${gate}${pin}`;
    const gated = (chip: string, d: string, dBar: string, enable: string): Link[] => [
      [d, at(chip, 1, "a")], [enable, at(chip, 1, "b")], [dBar, at(chip, 2, "a")], [enable, at(chip, 2, "b")],
      [at(chip, 1, "y"), at(chip, 3, "a")], [at(chip, 4, "y"), at(chip, 3, "b")],
      [at(chip, 2, "y"), at(chip, 4, "a")], [at(chip, 3, "y"), at(chip, 4, "b")],
    ];
    const circuit = board(
      [
        part("inv", "74ls04"), part("m", "74ls00"), part("s", "74ls00"),
        part("d", "switch", { closed: 0 }), ohms("rd", 1e3), part("clk", "switch", { closed: 0 }), ohms("rc", 1e3),
      ],
      [
        ["d.a", "vcc.pos"], ["d.b", "inv.1a"], ["rd.a", "inv.1a"], ["rd.b", "vcc.neg"],
        ["clk.a", "vcc.pos"], ["clk.b", "inv.2a"], ["rc.a", "inv.2a"], ["rc.b", "vcc.neg"],
        ...gated("m", "inv.1a", "inv.1y", "inv.2y"), ...gated("s", "m.3y", "m.4y", "inv.2a"),
      ],
    );
    let now = circuit;
    const runner = new HeadlessRunner();
    runner.load(now);
    runHost(runner);
    const q: string[] = [];
    for (const move of [
      { d: 1 }, { clk: 1 }, { d: 0 }, { clk: 0 }, { clk: 1 }, { d: 1 }, { clk: 0 }, { clk: 1 },
    ] as Record<string, 0 | 1>[]) {
      now = press(runner, now, move);
      runHost(runner);
      q.push(bits(runner.engine, "s.3y"));
    }
    expect(q.slice(1).join("")).toBe("1110001".slice(0, 7));
  });
});

describe("a loop with no stable state shows its average", () => {
  for (const [name, circuit, level] of [
    ["74LS04 wired to itself", ring(1), 1.825],
    ["ring of three 74LS04 gates", ring(3), 1.825],
    ["ring of five 74LS04 gates", ring(5), 1.825],
    ["ring of three 74HC14 gates", ring(3, "74hc14"), 2.5],
  ] as const) {
    it(`${name}: the clock runs, at every step size`, () => {
      for (const h of STEPS) expect(volts(start(circuit, h), "u.1y")).toBeCloseTo(level, 3);
      const runner = new HeadlessRunner();
      runner.load(circuit);
      runHost(runner, 0.1);
      expect(volts(runner.engine, "u.1y")).toBeCloseTo(level, 3);
    });
  }

  it("warns once per chip, with the frequency its gate delays give", () => {
    const engine = start(ring(3), 1e-3);
    const warnings = Object.values(engine.getWarnings());
    expect(warnings).toHaveLength(1);
    expect(warnings[0]).toMatchObject({ componentId: "u", code: "gate_loop_oscillation", since: 0 });
    expect(warnings[0]!.value).toBeCloseTo(1 / (2 * 3 * 20e-9), -1);
    expect(warnings[0]!.message).toContain("anything it clocks won't count");
    expect(warnings[0]!.detail).toBe("Oscillates at about 8.3 MHz. Average 1.82 V");
  });

  it("leaves a latch and a plain gate on the same chips alone", () => {
    const circuit = ring(3, "74ls04", [part("n", "74ls00")], [
      ["u.4y", "u.5a"], ["u.5y", "u.4a"], ["u.6a", "vcc.neg"],
      ["n.1y", "n.2b"], ["n.2y", "n.1b"], ["n.1a", "vcc.pos"], ["n.2a", "vcc.pos"],
    ]);
    for (const h of STEPS) {
      expect(bits(start(circuit, h), "u.1y", "u.2y", "u.3y", "u.4y", "u.5y", "u.6y", "n.1y", "n.2y")).toBe("???10110");
    }
  });

  it("a gate fed by the ring averages too, and what the ring clocks holds still", () => {
    const circuit = ring(3, "74ls04", [part("ff", "74hc74"), part("ctr", "cd4017"), ohms("load", 10e3)], [
      ["u.3y", "u.4a"], ["u.4y", "load.a"], ["load.b", "vcc.neg"],
      ["u.4y", "ff.clk1"], ["ff.q1_n", "ff.d1"], ["ff.pre1_n", "vcc.pos"], ["ff.clr1_n", "vcc.pos"], ["ff.clk2", "vcc.neg"],
      ["u.3y", "ctr.clk"], ["ctr.reset", "vcc.neg"], ["ctr.clkinh", "vcc.neg"],
    ]);
    const engine = start(circuit, 1e-3, 5);
    const before = [engine.getIcState("ff"), engine.getIcState("ctr")];
    for (let i = 0; i < 100; i++) {
      engine.step(1e-3);
      expect([engine.getIcState("ff"), engine.getIcState("ctr")]).toEqual(before);
    }
    expect(volts(engine, "u.4y")).toBeCloseTo(1.825 * (10e3 / (10e3 + 156.25)), 1);
  });

  it("draws its load current from both rails, in proportion", () => {
    const engine = start(ring(3, "74hc14", [ohms("load", 1e3)], [["u.1y", "load.a"], ["load.b", "vcc.neg"]]), 1e-3);
    const load = volts(engine, "u.1y") / 1e3;
    expect(load).toBeGreaterThan(2e-3);
    expect(Math.abs(engine.getElementI().vcc!)).toBeCloseTo(load / 2, 4);
  });

  /** 1y = NAND(en, 3y), closed through two more gates. */
  const gatedRing = (enabled: 0 | 1): SimCircuit => board(
    [part("u", "74ls00"), part("en", "switch", { closed: enabled }), ohms("pd", 1e3), part("ctr", "cd4017")],
    [
      ["en.a", "vcc.pos"], ["en.b", "u.1a"], ["pd.a", "u.1a"], ["pd.b", "vcc.neg"],
      ["u.1y", "u.2a"], ["u.1y", "u.2b"], ["u.2y", "u.3a"], ["u.2y", "u.3b"], ["u.3y", "u.1b"],
      ["u.3y", "ctr.clk"], ["ctr.reset", "vcc.neg"], ["ctr.clkinh", "vcc.neg"],
    ],
  );

  it("a gated ring starts and stops, and stops on the right levels every time", () => {
    const outputs = ["u.1y", "u.2y", "u.3y"];
    let circuit = gatedRing(0);
    const runner = new HeadlessRunner();
    runner.load(circuit);
    runHost(runner);
    expect(bits(runner.engine, ...outputs)).toBe("101");
    for (let round = 0; round < 3; round++) {
      circuit = press(runner, circuit, { en: 1 });
      runHost(runner);
      expect(bits(runner.engine, ...outputs)).toBe("???");
      circuit = press(runner, circuit, { en: 0 });
      runHost(runner);
      expect(bits(runner.engine, ...outputs)).toBe("101");
    }
  });

  it("follows an enable that changes while it runs, not only an edit", () => {
    const circuit = gatedRing(0);
    circuit.components = circuit.components.filter((comp) => comp.id !== "en" && comp.id !== "pd");
    circuit.wires = circuit.wires.filter((w) => !["en", "pd"].includes(w.from_component) && !["en", "pd"].includes(w.to_component));
    circuit.components.push({
      id: "gen", kind: "pulse_gen", pins: [{ id: "pos" }, { id: "neg" }],
      params: { v1: 0, v2: 5, td: 1e-3, tr: 1e-6, tf: 1e-6, pw: 1e-3, per: 2e-3 },
    });
    circuit.wires.push(
      { from_component: "gen", from_pin: "pos", to_component: "u", to_pin: "1a" },
      { from_component: "gen", from_pin: "neg", to_component: "vcc", to_pin: "neg" },
    );
    const runner = new HeadlessRunner();
    runner.load(circuit);
    const seen: string[] = [];
    for (let half = 0; half < 8; half++) {
      runHost(runner, half === 0 ? 0.5e-3 : 1e-3);
      seen.push(bits(runner.engine, "u.1y", "u.2y", "u.3y"));
    }
    expect(seen).toEqual(["101", "???", "101", "???", "101", "???", "101", "???"]);
  });

  it("a rolled-back step replays identically, in and out of the ring", () => {
    const engine = start(gatedRing(1), 1e-5, 3);
    const saved = engine.saveState();
    const run = (): unknown => {
      for (let i = 0; i < 5; i++) engine.step(1e-5);
      const { solverDiagnostics: _timing, ...state } = engine.saveState();
      return state;
    };
    const first = run();
    engine.restoreState(saved);
    expect(run()).toEqual(first);
  });

  it("a Schmitt oscillator timed by a resistor and a capacitor still oscillates", () => {
    const rc = (capacitance: number): SimCircuit => board(
      [part("u", "74hc14"), ohms("r", 10e3), part("c", "capacitor", { capacitance })],
      [["u.1y", "r.a"], ["r.b", "u.1a"], ["c.a", "u.1a"], ["c.b", "vcc.neg"]],
    );
    // T = RC·ln[(Vcc − VT−)·VT+ / ((Vcc − VT+)·VT−)] with the part's 2.7 V and 1.6 V.
    const period = (capacitance: number) => 10e3 * capacitance * Math.log((3.4 * 2.7) / (2.3 * 1.6));
    for (const capacitance of [10e-9, 100e-12]) {
      const runner = new HeadlessRunner();
      runner.load(rc(capacitance));
      let rises = 0;
      let last = "";
      runner.run({
        durationS: 20 * period(capacitance),
        onSample: () => {
          const now = bits(runner.engine, "u.1y");
          if (last === "0" && now === "1") rises++;
          last = now;
        },
      });
      expect(rises).toBeGreaterThanOrEqual(17);
      expect(rises).toBeLessThanOrEqual(21);
      expect(runner.engine.getWarnings()).toEqual({});
    }
  });
});

describe("a loop its capacitor slows by no more than its gates do", () => {
  it.each([10e-12, 20e-12, 30e-12])("is still simulated: two inverters, 1 kohm and %f F", (capacitance) => {
    const runner = new HeadlessRunner();
    runner.load(board(
      [part("u", "74hc14"), ohms("r", 1e3), part("c", "capacitor", { capacitance }), ohms("rs", 10e3)],
      [["u.1y", "u.2a"], ["u.1y", "r.a"], ["r.b", "c.a"], ["u.2y", "c.b"], ["c.a", "rs.a"], ["rs.b", "u.1a"]],
    ));
    const rises: number[] = [];
    let last = "";
    runner.run({
      durationS: 4e-6,
      onSample: ({ simTime }) => {
        const now = bits(runner.engine, "u.1y");
        if (last === "0" && now === "1") rises.push(simTime);
        last = now;
      },
    });
    // 60 ns of gate delay a cycle, 15 ns at each of four moves, and the capacitor's share on top.
    const period = (rises.at(-1)! - rises[0]!) / (rises.length - 1);
    expect(period).toBeGreaterThan(60e-9);
    expect(period).toBeLessThan(75e-9);
    expect(runner.engine.getWarnings()).toEqual({});
  });
});

describe("a loop with no stable state, when something else touches it", () => {
  const clamped = (base: Component): SimCircuit => ring(3, "74ls04", [base, ohms("rb", 1e3), part("q", "bjt_npn")], [
    ["base.neg", "vcc.neg"], ["base.pos", "rb.a"], ["rb.b", "q.b"], ["q.e", "vcc.neg"], ["q.c", "u.1a"],
  ]);

  it("stops when a transistor clamps it, however slowly, and starts again when that lets go", () => {
    const fast = pulse("base", 1e-4, 1e-4);
    const slow = { ...pulse("base", 1e-4, 1e-4), params: { ...fast.params, tr: 5e-5, tf: 5e-5 } };
    for (const base of [fast, slow]) {
      const runner = new HeadlessRunner();
      runner.load(clamped(base));
      runHost(runner, 0.9e-4);
      expect(bits(runner.engine, "u.1y", "u.2y")).toBe("??");
      runHost(runner, 0.8e-4);
      expect(bits(runner.engine, "u.1a", "u.1y", "u.2y")).toBe("010");
      runHost(runner, 2e-4);
      expect(bits(runner.engine, "u.1y", "u.2y")).toBe("??");
    }
  });

  it("does not tick what it clocks when a latch elsewhere gets its power", () => {
    const runner = new HeadlessRunner();
    runner.load(board(
      [part("u", "74ls04"), part("ctr", "cd4017"), part("n", "74ls00"), pulse("g", 1e-4)],
      [
        ["u.1y", "u.2a"], ["u.2y", "u.3a"], ["u.3y", "u.1a"],
        ["u.3y", "ctr.clk"], ["ctr.reset", "vcc.neg"], ["ctr.clkinh", "vcc.neg"],
        ["g.neg", "vcc.neg"], ["n.1y", "n.2b"], ["n.2y", "n.1b"], ["n.1a", "g.pos"], ["n.2a", "g.pos"],
      ],
      { n: "g.pos" },
    ));
    runHost(runner, 3e-4);
    expect(bits(runner.engine, "u.3y", "n.1y", "n.2y")).toBe("?10");
    expect(runner.engine.getIcState("ctr")).toMatchObject({ count: 0 });
  });

  it("settles gates of unlike speed closed into a loop by an edit, alone or beside a ring", () => {
    // n.1y = NAND(h.1y, n.1y) and h.1y = NOT n.1y: only n.1y HIGH is stable.
    const alone: Link[] = [["h.1y", "n.1a"], ["n.1y", "n.1b"], ["n.1y", "h.1a"]];
    const beside: Link[] = [["n.1y", "h.2a"], ["h.2y", "n.1a"], ["h.2y", "n.1b"], ["h.1y", "h.1a"]];
    for (const [links, outputs] of [[alone, ["n.1y", "h.1y"]], [beside, ["n.1y", "h.2y"]]] as const) {
      const chips = [part("n", "74ls00"), part("h", "74hc14")];
      const runner = new HeadlessRunner();
      runner.load(board(chips, links.map(([, input]) => ["vcc.neg", input])));
      runHost(runner);
      runner.load(board(chips, links));
      runHost(runner);
      expect(["01", "10"]).toContain(bits(runner.engine, ...outputs));
    }
  });

  it("handles several rings of different lengths at once", () => {
    const lengths = [7, 11, 13];
    const gate = (length: number, i: number) => `r${length}_${Math.floor(i / 6)}.${(i % 6) + 1}`;
    const circuit = board(
      lengths.flatMap((length) => Array.from({ length: Math.ceil(length / 6) }, (_, i) => part(`r${length}_${i}`, "74ls04"))),
      lengths.flatMap((length) => Array.from({ length }, (_, i): Link =>
        [`${gate(length, i)}y`, `${gate(length, (i + 1) % length)}a`])),
    );
    const engine = start(circuit, 1e-3, 5);
    const warnings = Object.values(engine.getWarnings());
    expect(warnings).toHaveLength(7);
    for (const warning of warnings) {
      const length = Number(/^r(\d+)_/.exec(warning.componentId)![1]);
      expect(warning.value! * 2 * length * 20e-9).toBeCloseTo(1, 9);
    }
  });

  it("gives the frequency of the whole loop, and names only the chips on it", () => {
    const warned = (circuit: SimCircuit) => Object.fromEntries(
      Object.values(start(circuit, 1e-3, 5).getWarnings()).map((w) => [w.componentId, Math.round(w.value! / 1e5) / 10]));
    // 20 ns for each 74LS04 gate and 15 ns for the 74HC14.
    expect(warned(board([part("u", "74ls04"), part("h", "74hc14")], [["u.1y", "u.2a"], ["u.2y", "h.1a"], ["h.1y", "u.1a"]])))
      .toEqual({ u: 9.1, h: 9.1 });
    expect(warned(ring(3, "74ls04", [part("m", "74ls157")], [
      ["u.1y", "m.1a"], ["m.1y", "m.2a"], ["m.sel", "vcc.neg"], ["m./oe", "vcc.neg"],
    ]))).toEqual({ u: 8.3 });
    expect(warned(board([part("f", "74ls32"), part("u", "74ls04"), ohms("r", 1e3)], [
      ["u.1y", "u.2a"], ["u.2y", "u.3a"], ["u.3y", "r.a"], ["r.b", "u.1a"], ["u.2y", "f.1a"], ["u.2y", "f.1b"],
    ]))).toEqual({ u: 8.3 });
  });

  it("warns again after the warnings are cleared, while it still runs", () => {
    const engine = start(ring(3), 1e-3, 5);
    engine.resetFailures();
    expect(Object.keys(engine.getWarnings())).toHaveLength(1);
  });
});

describe("relaxGateLoops", () => {
  /** Gates as boolean functions of the other outputs' levels. */
  function relax(gates: Record<string, (level: (output: string) => boolean) => boolean>, high: string[] = []) {
    const levels = new Map(Object.keys(gates).map((output) => [output, high.includes(output)]));
    const level = (output: string) => levels.get(output)!;
    const result = relaxGateLoops({
      outputs: Object.keys(gates),
      delay: () => 1,
      pending: () => undefined,
      getLevel: level,
      setLevel: (output, value) => void levels.set(output, value),
      solve: () => true,
      disagreeing: () => Object.keys(gates).filter((output) => gates[output]!(level) !== level(output)),
      observeFreeRun: () => {},
    })!;
    return {
      loop: [...result.loop].sort().join(""),
      freeRunning: [...result.freeRunning].sort().join(""),
      high: [...levels].filter(([, value]) => value).map(([output]) => output).sort().join(""),
    };
  }

  it("moves gates with no loop to the levels their inputs give, and reports none", () => {
    expect(relax({ a: () => true, b: (l) => !l("a"), c: (l) => !l("b") })).toEqual({ loop: "", freeRunning: "", high: "ac" });
  });

  it("settles a latch on its first gate, from either of the levels its gates chase between", () => {
    const latch = { a: (l: (o: string) => boolean) => !l("b"), b: (l: (o: string) => boolean) => !l("a") };
    expect(relax(latch)).toEqual({ loop: "ab", freeRunning: "", high: "a" });
    expect(relax(latch, ["a", "b"])).toEqual({ loop: "ab", freeRunning: "", high: "a" });
  });

  it("settles a latch beside a ring, and names the ring and the gate it feeds", () => {
    expect(relax({
      r: (l) => !l("t"), s: (l) => !l("r"), t: (l) => !l("s"),
      a: (l) => !l("b"), b: (l) => !l("a"), f: (l) => l("r"),
    })).toEqual({ loop: "abfrst", freeRunning: "frst", high: "a" });
  });

  it("gives up when a solve does not converge", () => {
    expect(relaxGateLoops({
      outputs: ["a"], delay: () => 1, pending: () => undefined, getLevel: () => false, setLevel: () => {}, solve: () => false,
      disagreeing: () => [], observeFreeRun: () => {},
    })).toBeNull();
  });

  it("measures the delay round the shortest loop through each output", () => {
    const drives = new Map([["a", ["b", "x"]], ["b", ["c"]], ["c", ["a", "b"]], ["x", []]]);
    const delay = (output: string) => (output === "c" ? 5 : 1);
    expect(shortestGateLoops(drives, delay)).toEqual(new Map([["a", 7], ["b", 6], ["c", 6]]));
  });

  it("puts a free-running output midway between its family's levels", () => {
    expect(freeRunningLevel("LS-TTL", 5)).toBeCloseTo((3.4 + 0.25) / 2, 12);
    expect(freeRunningLevel("HC-CMOS", 5)).toBe(2.5);
    expect(freeRunningLevel(undefined, 3.3)).toBe(1.65);
  });
});
