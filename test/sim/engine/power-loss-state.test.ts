/**
 * Latches, counters, registers and RAM forget what they held when their
 * supply goes away, and power up as they do in a new circuit. On 0.9.0 they
 * came back exactly as they were. A sag that stops above the level where a
 * chip forgets only turns its outputs off. EEPROMs keep their contents.
 */
import { describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../../src/host/headless.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];

const PINS: Record<string, string> = {
  voltage_source: "pos neg",
  pulse_gen: "pos neg",
  "74ls00": "1a 1b 1y 2a 2b 2y gnd 3y 3a 3b 4y 4a 4b vcc",
  "74ls04": "1a 1y 2a 2y 3a 3y gnd 4y 4a 5y 5a 6y 6a vcc",
  "74ls161": "/clr clk a b c d enp gnd /load ent qd qc qb qa rco vcc",
  "74ls173": "m n q1 q2 q3 q4 clk gnd g1 g2 d4 d3 d2 d1 /clr vcc",
  "74ls189": "a0 /cs /we d1 /o1 d2 /o2 gnd /o3 d3 /o4 d4 a3 a2 a1 vcc",
  "74hc595": "qb qc qd qe qf qg qh gnd qh2 /srclr srclk rclk /oe ser qa vcc",
  "74hc165": "/pl cp d4 d5 d6 d7 /q7 gnd q7 ds d0 d1 d2 d3 cp_inh vcc",
  "74hc74": "clr1_n d1 clk1 pre1_n q1 q1_n gnd q2_n q2 pre2_n clk2 d2 clr2_n vcc",
  "28c16": "a7 a6 a5 a4 a3 a2 a1 a0 io0 io1 io2 gnd io3 io4 io5 io6 io7 /ce a10 /oe /we a9 a8 vcc",
  cd4060: "q12 q13 q14 q6 q5 q7 q4 gnd ctc rtc rs mr q9 q8 q10 vcc",
  max7219: "din dig0 dig4 gnd dig6 dig2 dig3 dig7 gnd2 dig5 dig1 cs clk sega segf segb segg iset vcc segc sege segdp segd dout",
  cd4017: "q5 q1 q0 q2 q6 q7 q3 gnd q8 q4 q9 co clkinh clk reset vcc",
  cd4511: "b c lt_n bl_n le d a gnd e d_out c_out b_out a_out g f vcc",
};

const part = (id: string, kind: string, params: Record<string, number | string> = {}): Component =>
  ({ id, kind, pins: PINS[kind]!.split(" ").map((pin) => ({ id: pin })), params });

/** The chip's own supply: 5 V, then `low` from 1 ms to 2 ms, then 5 V again, over `ramp` each way. */
const sagging = (low: number, ramp = 1e-6): Component =>
  part("supply", "pulse_gen", { v1: 5, v2: low, td: 1e-3, tr: ramp, tf: ramp, pw: 1e-3, per: 10 });

/** `chip` on the sagging supply, its inputs at the given steady levels ("1", "0") of a supply that stays on. */
function board(chip: Component, low: number, high: string, ground: string, links: [string, string][] = []): SimCircuit {
  const all: [string, string][] = [
    ["supply.pos", `${chip.id}.vcc`], ["supply.neg", `${chip.id}.gnd`], ["on.neg", "supply.neg"],
    ...high.split(" ").filter(Boolean).map((pin): [string, string] => ["on.pos", `${chip.id}.${pin}`]),
    ...ground.split(" ").filter(Boolean).map((pin): [string, string] => ["on.neg", `${chip.id}.${pin}`]),
    ...links,
  ];
  return {
    components: [part("on", "voltage_source", { voltage: 5 }), sagging(low), chip],
    wires: all.map(([from, to]) => {
      const [fromComponent, fromPin] = from.split(".") as [string, string];
      const [toComponent, toPin] = to.split(".") as [string, string];
      return { from_component: fromComponent, from_pin: fromPin, to_component: toComponent, to_pin: toPin };
    }),
  };
}

/** Give the chip's state these values at 0.5 ms, run past the sag, and read it back. */
function through(circuit: SimCircuit, held: Record<string, number>): Record<string, number> {
  const runner = new HeadlessRunner();
  runner.load(circuit);
  runner.run({ durationS: 0.5e-3 });
  const { icState } = (runner.engine as unknown as { state: { icState: Map<string, Record<string, number>> } }).state;
  icState.set("c", { ...icState.get("c"), ...held });
  runner.run({ durationS: 0.25e-3 });
  expect(runner.engine.getIcState("c")).toMatchObject(held);
  runner.run({ durationS: 2.25e-3 });
  expect(runner.engine.simTime).toBeCloseTo(3e-3, 9);
  return runner.engine.getIcState("c")!;
}

describe("a clocked chip that loses its supply", () => {
  const words = (word: number) => Object.fromEntries(Array.from({ length: 16 }, (_, i) => [`mem${i}`, word]));
  // kind, inputs held HIGH, inputs held LOW, what it holds, what it powers up with, and two sags that turn its
  // outputs off: one it remembers through and one it does not. LS stops driving at 4.275 V and forgets at 2.5 V,
  // 74HC at 1.8 V and 1.0 V, CD4000 at 2.7 V and 1.5 V, the MAX7219 at 3.6 V and 2.0 V.
  const chips: [string, string, string, Record<string, number>, Record<string, number>, number, number][] = [
    ["74ls161", "/clr /load clk", "a b c d enp ent", { count: 9 }, { count: 0 }, 2.7, 2.3],
    ["74ls173", "g1 g2", "m n /clr clk d1 d2 d3 d4", { q1: 1, q3: 1 }, { q1: 0, q3: 0 }, 2.7, 2.3],
    ["74ls189", "/we", "a0 a1 a2 a3 d1 d2 d3 d4 /cs", words(6), words(0xf), 2.7, 2.3],
    ["74hc595", "/srclr", "srclk rclk ser /oe", { shift: 0x5a, latch: 0xa5 }, { shift: 0, latch: 0 }, 1.2, 0.8],
    ["74hc165", "/pl", "cp cp_inh ds d0 d1 d2 d3 d4 d5 d6 d7", { shift: 0x5a }, { shift: 0 }, 1.2, 0.8],
    ["74hc74", "clr1_n pre1_n clr2_n pre2_n clk1", "d1 d2 clk2", { q1: 1, q1n: 0 }, { q1: 0, q1n: 1 }, 1.2, 0.8],
    ["cd4017", "clk", "clkinh reset", { count: 7 }, { count: 0 }, 1.7, 1.3],
    ["cd4060", "", "rs mr", { count: 1234 }, { count: 0 }, 1.7, 1.3],
    ["max7219", "cs", "din clk", { dig0: 0x3c, intensity: 9, shutdown: 1 }, { dig0: 0, intensity: 0, shutdown: 0 }, 2.2, 1.8],
    ["cd4511", "le lt_n bl_n", "a b c d", { latchedBcd: 7 }, { latchedBcd: 0 }, 1.7, 1.3],
  ];
  for (const [kind, high, ground, held, fresh, keeps, forgets] of chips) {
    it(`${kind} starts afresh after a sag to ${forgets} V, but remembers through one to ${keeps} V`, () => {
      const chip = part("c", kind);
      for (const low of [0, forgets]) expect(through(board(chip, low, high, ground), held)).toMatchObject(fresh);
      for (const low of [keeps, 4.4]) expect(through(board(chip, low, high, ground), held)).toMatchObject(held);
    });
  }

  it("turns its outputs off before it forgets, on a slow ramp down and up", () => {
    // 5 V to 0 V over 5 ms from 1 ms on: 4.275 V at 1.725 ms, 2.5 V at 3.5 ms. Back up from 7 ms: 4.275 V at 11.275 ms.
    const circuit = board(part("c", "74ls161"), 0, "/clr /load clk", "a b c d enp ent");
    circuit.components = circuit.components.map((comp) => (comp.id === "supply" ? sagging(0, 5e-3) : comp));
    const runner = new HeadlessRunner();
    runner.load(circuit);
    const { icState } = (runner.engine as unknown as { state: { icState: Map<string, Record<string, number>> } }).state;
    icState.set("c", { count: 9, lastClk: 1 });
    const seen = [1.5e-3, 1.9e-3, 3.3e-3, 3.7e-3, 11e-3, 12e-3].map((time) => {
      runner.run({ durationS: time - runner.engine.simTime });
      const net = runner.engine.nets.find((n) => n.pins.some(([id, pin]) => id === "c" && pin === "qa"))!;
      return [runner.engine.getIcState("c")!.count, runner.engine.getNetV()[net.id]! > 2];
    });
    expect(seen).toEqual([[9, true], [9, false], [9, false], [0, false], [0, false], [0, false]]);
  });

  it("is not cleared by a supply above its range, though it stops driving there", () => {
    expect(through(board(part("c", "74ls161"), 6.5, "/clr /load clk", "a b c d enp ent"), { count: 9 })).toMatchObject({ count: 9 });
  });
});

it("a 28C16 EEPROM keeps its contents", () => {
  const runner = new HeadlessRunner();
  runner.load(board(part("c", "28c16"), 0, "/we /oe", `${Array.from({ length: 11 }, (_, i) => `a${i}`).join(" ")} /ce`));
  runner.run({ durationS: 0.5e-3 });
  const { eeproms } = (runner.engine as unknown as { state: { eeproms: Map<string, { bytes: Uint8Array }> } }).state;
  eeproms.get("c")!.bytes[5] = 0x42;
  runner.run({ durationS: 2.5e-3 });
  expect(eeproms.get("c")!.bytes[5]).toBe(0x42);
});

describe("a latch made of gates that loses its supply", () => {
  it("comes back on the side it first powers up on, not the one it was set to", () => {
    const latch = (low: number) => board(part("c", "74ls04"), low, "", "3a 4a 5a 6a", [["c.1y", "c.2a"], ["c.2y", "c.1a"]]);
    const set = { "delay:1y": 0, "delay:2y": 1 };
    expect(through(latch(0), set)).toMatchObject({ "delay:1y": 1, "delay:2y": 0 });
    expect(through(latch(2.3), set)).toMatchObject({ "delay:1y": 1, "delay:2y": 0 });
    for (const low of [2.7, 4.4]) expect(through(latch(low), set)).toMatchObject(set);
  });
});

it("an HD44780 display is blank and off again", () => {
  const lcd: Component = {
    id: "c", kind: "hd44780", params: {},
    pins: "vss vdd v0 rs rw e d0 d1 d2 d3 d4 d5 d6 d7 a k".split(" ").map((id) => ({ id })),
  };
  const links = [["supply.pos", "c.vdd"], ["supply.neg", "c.vss"], ["supply.neg", "c.rw"], ["supply.neg", "c.e"], ["supply.neg", "c.rs"]];
  for (const [low, on] of [[0, false], [1.3, false], [1.7, true], [4.9, true]] as const) {
    const engine = new SimEngine();
    engine.load({
      components: [sagging(low), lcd],
      wires: links.map(([from, to]) => {
        const [a, ap] = from!.split("."), [b, bp] = to!.split(".");
        return { from_component: a!, from_pin: ap!, to_component: b!, to_pin: bp! };
      }),
    });
    const { lcds } = (engine as unknown as { state: { lcds: Map<string, { displayOn: boolean }> } }).state;
    lcds.set("c", { ...lcds.get("c")!, displayOn: true });
    for (let i = 0; i < 30; i++) engine.step(1e-4);
    expect(lcds.get("c")!.displayOn).toBe(on);
  }
});

describe("a 555 that loses its supply", () => {
  it("forgets that its output was LOW", () => {
    // Trigger and threshold rest between their comparator levels, so only the flip-flop decides the output.
    const circuit = (low: number): SimCircuit => {
      const timer: Component = { id: "c", kind: "ne555", pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })), params: {} };
      const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
      return {
        components: [sagging(low), timer, ...["r1", "r2"].map((id) =>
          ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1e4 } }))],
        wires: [
          wire("supply", "pos", "c", "8"), wire("supply", "neg", "c", "1"), wire("supply", "pos", "c", "4"),
          wire("supply", "pos", "r1", "a"), wire("r1", "b", "r2", "a"), wire("r2", "b", "supply", "neg"),
          wire("r1", "b", "c", "2"), wire("r1", "b", "c", "6"),
        ],
      };
    };
    for (const [low, after] of [[0, true], [2.3, true], [2.7, false], [4.6, false]] as const) {
      const engine = new SimEngine();
      engine.load(circuit(low));
      const { ne555s } = (engine as unknown as { state: { ne555s: Map<string, { outHigh: boolean }> } }).state;
      ne555s.set("c", { outHigh: false });
      for (let i = 0; i < 30; i++) engine.step(1e-4);
      expect(ne555s.get("c")).toMatchObject({ outHigh: after });
    }
  });
});

describe("a chip whose supply does not really go away", () => {
  const generic = (id: string, kind: string, pins: string, params: Record<string, number>): Component =>
    ({ id, kind, pins: pins.split(" ").map((pin) => ({ id: pin })), params });
  const wires = (links: string[]) => links.map((link) => {
    const [from, to] = link.split(" ") as [string, string];
    const [a, ap] = from.split("."), [b, bp] = to.split(".");
    return { from_component: a!, from_pin: ap!, to_component: b!, to_pin: bp! };
  });
  const clock = part("clk", "pulse_gen", { v1: 0, v2: 3.3, td: 1e-4, tr: 1e-7, tf: 1e-7, pw: 1e-4, per: 10 });

  it("keeps its count when a button hands the rail from a battery to a bench supply", () => {
    // The supply had let go of the rail, and switches back on only after the load's first solve, which reads 0 V.
    const circuit = (closed: number): SimCircuit => ({
      components: [
        generic("psu", "bench_psu", "pos neg", { voltage: 5, iLimit: 1 }),
        part("battery", "voltage_source", { voltage: 5.4 }),
        generic("button", "push_button", "a b", { closed }),
        part("c", "74ls161"),
        clock,
      ],
      wires: wires([
        "psu.neg battery.neg", "battery.pos button.a", "button.b psu.pos", "psu.pos c.vcc", "psu.neg c.gnd", "clk.pos c.clk",
        "clk.neg psu.neg", ...["/clr", "/load", "enp", "ent"].map((pin) => `psu.pos c.${pin}`), ...["a", "b", "c", "d"].map((pin) => `psu.neg c.${pin}`),
      ]),
    });
    const runner = new HeadlessRunner();
    runner.load(circuit(1));
    runner.run({ durationS: 1e-3 });
    expect(runner.engine.getIcState("c")!.count).toBe(1);
    runner.load(circuit(0));
    expect(runner.engine.getIcState("c")!.count).toBe(1);
    runner.run({ durationS: 1e-3 });
    expect(runner.engine.getIcState("c")!.count).toBe(1);
  });

  it("keeps a flip-flop set when a Pico's regulator takes the rail over from another supply", () => {
    // The regulator switches on after the step in which the other supply has gone, and that step reads 0 V.
    const circuit: SimCircuit = {
      components: [
        generic("pico", "raspberry_pi_pico", "3v3 gnd vbus vsys gp0", { vcc: 3.3 }),
        part("other", "pulse_gen", { v1: 4.4, v2: 0, td: 1e-3, tr: 1e-5, tf: 1e-5, pw: 1e-3, per: 10 }),
        generic("diode", "diode", "a k", { Is: 1e-9, n: 1 }),
        generic("load", "resistor", "a b", { resistance: 1e3 }),
        part("c", "74hc74"),
        clock,
      ],
      wires: wires([
        "pico.gnd other.neg", "other.pos diode.a", "diode.k pico.3v3", "pico.3v3 load.a", "load.b pico.gnd", "clk.pos c.clk1", "clk.neg pico.gnd",
        "pico.gnd c.gnd", "pico.gnd c.d2", "pico.gnd c.clk2", ...["vcc", "clr1_n", "pre1_n", "clr2_n", "pre2_n", "d1"].map((pin) => `pico.3v3 c.${pin}`),
      ]),
    };
    const runner = new HeadlessRunner();
    runner.load(circuit);
    for (const until of [0.9e-3, 1.5e-3, 2.9e-3]) {
      runner.run({ durationS: until - runner.engine.simTime });
      expect(runner.engine.getIcState("c")!.q1).toBe(1);
    }
  });

  it("wakes from a sag as it was, however slowly the supply comes back", () => {
    // A reset NAND latch clocking a flip-flop from the output that is LOW, and one from the output that is HIGH.
    for (const [clockedBy, rises] of [["1y", 0], ["2y", 1]] as const) {
      for (const [ramp, h] of [[20e-3, 1e-5], [20e-3, 1e-4], [1e-3, 1e-6], [1e-3, 1e-5]] as const) {
        const circuit = board(part("c", "74ls00"), 3.5, "1a 2a", "", [
          ["c.1y", "c.2b"], ["c.2y", "c.1b"], [`c.${clockedBy}`, "ff.clk1"], ["ff.q1_n", "ff.d1"], ["on.pos", "ff.vcc"], ["on.neg", "ff.gnd"],
          ["on.pos", "ff.clr1_n"], ["on.pos", "ff.pre1_n"], ["on.pos", "ff.clr2_n"], ["on.pos", "ff.pre2_n"], ["on.neg", "ff.d2"], ["on.neg", "ff.clk2"],
        ]);
        circuit.components = circuit.components.map((comp) => (comp.id === "supply" ? sagging(3.5, ramp) : comp));
        circuit.components.push(part("ff", "74hc74"));
        const engine = new SimEngine();
        engine.load(circuit);
        const { icState } = (engine as unknown as { state: { icState: Map<string, Record<string, number>> } }).state;
        const reset = { "delay:1y": 0, "delay:2y": 1 };
        icState.set("c", { ...icState.get("c"), ...reset });
        engine.step(1e-6);
        const before = engine.getIcState("ff")!.q1!;
        while (engine.simTime < 2e-3 + 2 * ramp + 1e-4) engine.step(h);
        expect(engine.getIcState("c")).toMatchObject(reset);
        // Its outputs go off and come on again, which is one rise of the HIGH one and none of the LOW one.
        expect(Math.abs(engine.getIcState("ff")!.q1! - before)).toBe(rises);
      }
    }
  });
});
