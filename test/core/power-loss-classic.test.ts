/**
 * MEMLOSS1: a chip that holds state forgets it when its supply falls below its own forget level, and powers up as in
 * a new circuit; a sag that stops above that level only turns its outputs off. EEPROMs keep their contents. Classic
 * (8f120b00, test/sim/engine/power-loss-state.test.ts) is the reference: the core must show the same outputs and
 * registers after the sag. The levels (LS 2.5 V, 74HC 1.0 V, CD4000 1.5 V, the 555 2.5 V) are classic's
 * FORGET_LEVELS_V; the MAX7219 and the HD44780 are covered on a board's pins in their own files.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];

beforeAll(async () => {
  await initCore();
});

const H = 10e-6;
const PINS: Record<string, string> = {
  "74ls161": "/clr clk a b c d enp gnd /load ent qd qc qb qa rco vcc",
  "74ls173": "m n q1 q2 q3 q4 clk gnd g1 g2 d4 d3 d2 d1 /clr vcc",
  "74ls189": "a0 /cs /we d1 /o1 d2 /o2 gnd /o3 d3 /o4 d4 a3 a2 a1 vcc",
  "74hc595": "qb qc qd qe qf qg qh gnd qh2 /srclr srclk rclk /oe ser qa vcc",
  "74hc165": "/pl cp d4 d5 d6 d7 /q7 gnd q7 ds d0 d1 d2 d3 cp_inh vcc",
  "74hc74": "clr1_n d1 clk1 pre1_n q1 q1_n gnd q2_n q2 pre2_n clk2 d2 clr2_n vcc",
  cd4017: "q5 q1 q0 q2 q6 q7 q3 gnd q8 q4 q9 co clkinh clk reset vcc",
  cd4060: "clk_in reset q4 q5 q6 q7 q8 q9 q10 q12 q13 q14 rtc ctc vcc gnd",
  cd4511: "lt_n bl_n le a b c d a_out b_out c_out d_out e_out f_out g_out vcc gnd",
  "28c16": "a7 a6 a5 a4 a3 a2 a1 a0 io0 io1 io2 gnd io3 io4 io5 io6 io7 /ce a10 /oe /we a9 a8 vcc",
  "28c256": "a14 a12 a7 a6 a5 a4 a3 a2 a1 a0 io0 io1 io2 gnd io3 io4 io5 io6 io7 /ce a10 /oe a11 a9 a8 a13 /we vcc",
};

const part = (id: string, kind: string, params: Record<string, number | string> = {}): Component =>
  ({ id, kind, pins: PINS[kind]!.split(" ").map((pin) => ({ id: pin })), params }) as Component;
const pulse = (id: string, params: Record<string, number>): Component =>
  ({ id, kind: "pulse_gen", pins: [{ id: "pos" }, { id: "neg" }], params }) as Component;

/** The chip's own supply: 5 V, then `low` from 1 ms to 2 ms, then 5 V again (1 us ramps). */
const sagging = (low: number): Component => pulse("supply", { v1: 5, v2: low, td: 1e-3, tr: 1e-6, tf: 1e-6, pw: 1e-3, per: 10 });
/** One edge pair on a steady supply: `from` V, `to` V at `td`, back at `td + pw`. */
const once = (id: string, from: number, to: number, td: number, pw: number): Component =>
  pulse(id, { v1: from, v2: to, td, tr: 1e-6, tf: 1e-6, pw, per: 10 });

interface Case {
  kind: string;
  /** Inputs on the steady 5 V, inputs on its ground, and each driven input's source. */
  high: string;
  ground: string;
  drive: [Component, string][];
  /** Outputs read as levels; the forget level; whether the chip's held state differs from power-up. */
  outs: string;
  forget: number;
  params?: Record<string, number | string>;
}

// Each case writes a state that differs at the outputs from what the chip powers up with, by 0.5 ms.
const CASES: Case[] = [
  // One count: QA HIGH; power-up 0.
  { kind: "74ls161", high: "/clr /load enp ent", ground: "a b c d", drive: [[once("k", 0, 5, 0.2e-3, 0.1e-3), "clk"]], outs: "qa qb qc qd", forget: 2.5 },
  // Q1 and Q3 loaded HIGH (G1, G2, M, N low: loading and driving); power-up all LOW.
  { kind: "74ls173", high: "d1 d3", ground: "m n g1 g2 /clr d2 d4", drive: [[once("k", 0, 5, 0.2e-3, 0.1e-3), "clk"]], outs: "q1 q2 q3 q4", forget: 2.5 },
  // Word 0 written 0b0001 by one /WE pulse: /O1 LOW, the rest HIGH; power-up 0xF (every /O LOW).
  { kind: "74ls189", high: "d1", ground: "a0 a1 a2 a3 /cs d2 d3 d4", drive: [[once("k", 5, 0, 0.2e-3, 0.1e-3), "/we"]], outs: "/o1 /o2 /o3 /o4", forget: 2.5 },
  // SER HIGH shifted once, then latched: QA HIGH; power-up 0.
  { kind: "74hc595", high: "/srclr ser", ground: "/oe", drive: [[once("k", 0, 5, 0.2e-3, 0.1e-3), "srclk"], [once("r", 0, 5, 0.4e-3, 0.05e-3), "rclk"]], outs: "qa qb qh", forget: 1.0 },
  // D7 loaded by one /PL pulse: Q7 HIGH; power-up 0.
  { kind: "74hc165", high: "d7", ground: "cp cp_inh ds d0 d1 d2 d3 d4 d5 d6", drive: [[once("k", 5, 0, 0.2e-3, 0.1e-3), "/pl"]], outs: "q7 /q7", forget: 1.0 },
  // D1 clocked into flip-flop 1: Q1 HIGH; power-up Q1 LOW.
  { kind: "74hc74", high: "clr1_n pre1_n clr2_n pre2_n d1", ground: "d2 clk2", drive: [[once("k", 0, 5, 0.2e-3, 0.1e-3), "clk1"]], outs: "q1 q1_n q2", forget: 1.0 },
  // One count: Q1 HIGH; power-up Q0.
  { kind: "cd4017", high: "", ground: "clkinh reset", drive: [[once("k", 0, 5, 0.2e-3, 0.1e-3), "clk"]], outs: "q0 q1 q2", forget: 1.5 },
  // Counting falling edges every 40 us from 0.1 ms: 20 by 0.9 ms (Q5 HIGH, Q4 LOW); after the sag the count restarts
  // from 0, so 3 ms shows 25 (Q4 and Q5 HIGH), where one that remembered would show 45 (Q6 HIGH).
  { kind: "cd4060", high: "", ground: "reset", drive: [[pulse("k", { v1: 0, v2: 5, td: 0.1e-3, tr: 1e-6, tf: 1e-6, pw: 20e-6, per: 40e-6 }), "clk_in"]], outs: "q4 q5 q6 q7", forget: 1.5 },
  // BCD 1 latched by LE rising: segments b and c; power-up 0 (a to f) and LE stays HIGH, so the latch holds 0.
  { kind: "cd4511", high: "lt_n bl_n a", ground: "b c d", drive: [[once("k", 0, 5, 0.2e-3, 5), "le"]], outs: "a_out b_out c_out d_out e_out f_out g_out", forget: 1.5 },
];

function circuit(c: Case, low: number): SimCircuit {
  const wires: [string, string][] = [
    ["supply.pos", "c.vcc"], ["supply.neg", "c.gnd"], ["on.neg", "supply.neg"],
    ...c.high.split(" ").filter(Boolean).map((pin): [string, string] => ["on.pos", `c.${pin}`]),
    ...c.ground.split(" ").filter(Boolean).map((pin): [string, string] => ["on.neg", `c.${pin}`]),
  ];
  for (const [source, pin] of c.drive) wires.push([`${source.id}.pos`, `c.${pin}`], [`${source.id}.neg`, "on.neg"]);
  return {
    components: [{ id: "on", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } } as Component, sagging(low), part("c", c.kind, c.params), ...c.drive.map(([s]) => s)],
    wires: wires.map(([from, to]) => {
      const [fromComponent, fromPin] = from.split(".") as [string, string];
      const [toComponent, toPin] = to.split(".") as [string, string];
      return { from_component: fromComponent, from_pin: fromPin, to_component: toComponent, to_pin: toPin };
    }),
  };
}

/** The outputs' levels (HIGH above 2.5 V) on both engines at 0.9 ms (held) and 3 ms (after the sag). */
function levels(circuit: SimCircuit, outs: string): { classic: string[]; core: string[] } {
  const classic = new SimEngine();
  classic.load(circuit);
  const core = new CoreEngine();
  core.load(circuit, CORE_IMPLEMENTED_KINDS);
  const pins = outs.split(" ");
  const read = (netV: Record<string, number>, net: (pin: string) => string | undefined) =>
    pins.map((pin) => `${pin}=${(netV[net(pin)!] ?? NaN) > 2.5 ? 1 : 0}`).join(" ");
  const classicNet = (pin: string) => classic.nets.find((n) => n.pins.some(([id, p]) => id === "c" && p === pin))?.id;
  const out = { classic: [] as string[], core: [] as string[] };
  try {
    for (let i = 1; i <= 300; i++) {
      classic.step(H);
      core.advance(i * H);
      if (i === 90 || i === 300) {
        out.classic.push(read(classic.getNetV(), classicNet));
        out.core.push(read(core.getNetV(), (pin) => core.getNetIdForPin("c", pin)));
      }
    }
  } finally {
    core.dispose();
  }
  return out;
}

describe("a chip that holds state loses its supply, core vs classic (MEMLOSS1)", () => {
  for (const c of CASES) {
    it(`${c.kind}: below ${c.forget} V it powers up afresh, above it it remembers, as classic`, () => {
      for (const low of [0, c.forget - 0.2]) {
        const run = levels(circuit(c, low), c.outs);
        // Classic forgets: what it shows after the sag is not what it held (the case is not vacuous).
        expect(run.classic[1], `classic at ${low} V`).not.toEqual(run.classic[0]);
        expect(run.core, `sag to ${low} V`).toEqual(run.classic);
      }
      for (const low of [c.forget + 0.2, 4.4]) {
        const run = levels(circuit(c, low), c.outs);
        if (c.kind !== "cd4060") expect(run.classic[1], `classic at ${low} V`).toEqual(run.classic[0]);
        expect(run.core, `sag to ${low} V`).toEqual(run.classic);
      }
    });
  }

  it("ne555: below 2.5 V its flip-flop powers up with OUT HIGH, above it OUT stays LOW, as classic", () => {
    // TRIG and THR rest at half the supply, between the comparator levels; a RST pulse at 0.2 ms sets OUT LOW.
    for (const [low, high] of [[0, true], [2.3, true], [2.7, false], [4.6, false]] as const) {
      const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
      const res = (id: string): Component => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1e4 } }) as Component;
      const timer: SimCircuit = {
        components: [
          { id: "on", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } } as Component,
          sagging(low), { id: "c", kind: "ne555", pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })), params: {} } as Component,
          res("r1"), res("r2"), once("k", 5, 0, 0.2e-3, 0.1e-3),
        ],
        wires: [
          wire("supply", "pos", "c", "8"), wire("supply", "neg", "c", "1"), wire("on", "neg", "supply", "neg"),
          wire("supply", "pos", "r1", "a"), wire("r1", "b", "r2", "a"), wire("r2", "b", "supply", "neg"),
          wire("r1", "b", "c", "2"), wire("r1", "b", "c", "6"), wire("k", "pos", "c", "4"), wire("k", "neg", "on", "neg"),
        ],
      };
      const run = levels(timer, "3");
      expect(run.classic[0], `classic before the ${low} V sag`).toBe("3=0");
      expect(run.classic[1], `classic after the ${low} V sag`).toBe(high ? "3=1" : "3=0");
      expect(run.core, `sag to ${low} V`).toEqual(run.classic);
    }
  });

  for (const kind of ["28c16", "28c256"]) {
    it(`${kind}: an EEPROM keeps its contents through a sag to 0 V, as classic`, () => {
      // Byte 0 is 0x5A; /CE and /OE low, /WE high: the IO pins show it before and after the outage.
      const address = Array.from({ length: kind === "28c16" ? 11 : 15 }, (_, i) => `a${i}`).join(" ");
      const c: Case = { kind, high: "/we", ground: `${address} /ce /oe`, drive: [], outs: "io0 io1 io2 io3 io4 io5 io6 io7", forget: 0, params: { contents: "Wg==" } };
      const run = levels(circuit(c, 0), c.outs);
      expect(run.classic).toEqual(Array(2).fill("io0=0 io1=1 io2=0 io3=1 io4=1 io5=0 io6=1 io7=0"));
      expect(run.core).toEqual(run.classic);
    });
  }
});
