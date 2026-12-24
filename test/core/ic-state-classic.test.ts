/**
 * W4AVR-47: `getIcState` on the core against classic for the clocked ICs a board drives (74hc595 { shift, latch },
 * 74hc165 { shift, lastClk, lastLoad } (P0-IC), cd4017 and 74ls161 { count }, 74hc74 { q1, q1n, q2 }, 74ls173 { q1..q4 }).
 *
 * The working of the steps: the program is ldi, out DDRB (sketch cycles 0 and 1), then per write ldi, out PORTB
 * (2 cycles) and WAIT (2 ldi, then 1000 turns of 4 cycles, the last branch not taken: 4001 cycles). So write i's OUT
 * is at sketch cycle 3 + 4003 i, and the core's record changes on `physicalStep` of that cycle (edge-steps.ts). Classic's
 * step for each change is written beside it, its recorded 0.10.0 limit: one step late on some writes made after the
 * 16 steps that follow the DDRB write, never more. No two writes share a step.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { expectEdges, physicalStep, type Edge } from "./edge-steps.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";

const H = 100e-6;
const DDRB = 0x04;
const PORTB = 0x05;

const avr = {
  ldi: (d: number, k: number) => 0xe000 | ((k & 0xf0) << 4) | ((d - 16) << 4) | (k & 0x0f),
  out: (a: number, r: number) => 0xb800 | ((a & 0x30) << 5) | (r << 4) | (a & 0x0f),
  sbiw: (d: 24, k: number) => 0x9700 | ((k & 0x30) << 2) | (((d - 24) >> 1) << 4) | (k & 0x0f),
  brne: (k: number) => 0xf401 | ((k & 0x7f) << 3),
  halt: 0xcfff,
};

/** ~250 us at 16 MHz: 1000 turns of sbiw (2 cycles) + brne (2 cycles). */
const WAIT = [avr.ldi(25, 1000 >> 8), avr.ldi(24, 1000 & 0xff), avr.sbiw(24, 1), avr.brne(-2)];

/** D8-D12 (PB0-PB4) as outputs, then each value written to port B, a wait after each. */
function program(writes: number[]): number[] {
  return [avr.ldi(16, 0x1f), avr.out(DDRB, 16), ...writes.flatMap((v) => [avr.ldi(16, v), avr.out(PORTB, 16), ...WAIT]), avr.halt];
}

function intelHex(words: number[]): string {
  const bytes = words.flatMap((word) => [word & 0xff, (word >> 8) & 0xff]);
  const lines: string[] = [];
  for (let at = 0; at < bytes.length; at += 16) {
    const data = bytes.slice(at, at + 16);
    const record = [data.length, (at >> 8) & 0xff, at & 0xff, 0x00, ...data];
    const checksum = -record.reduce((sum, b) => sum + b, 0) & 0xff;
    lines.push(":" + [...record, checksum].map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(""));
  }
  lines.push(":00000001FF");
  return lines.join("\n") + "\n";
}

/** An Uno running `writes` and one chip `kind`, wired by `wires` (Uno pins on the left, `u.<pin>` for the chip's own). */
function board(writes: number[], kind: string, pins: string[], wires: Array<[string, string]>): SimCircuit {
  return {
    components: [
      { id: "uno", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((pin) => ({ id: pin.id })), params: { vcc: 5, hex: intelHex(program(writes)), usb_power: 1 } },
      { id: "u", kind, pins: pins.map((id) => ({ id })), params: {} },
    ],
    wires: wires.map(([from, to]) => {
      const [fc, fp] = from.startsWith("u.") ? ["u", from.slice(2)] : ["uno", from];
      return { from_component: fc, from_pin: fp, to_component: "u", to_pin: to };
    }),
  };
}

const POWER: Array<[string, string]> = [["5v", "vcc"], ["gnd", "gnd"]];

const HC595 = ["qb", "qc", "qd", "qe", "qf", "qg", "qh", "gnd", "qh2", "/srclr", "srclk", "rclk", "/oe", "ser", "qa", "vcc"];
const HC165 = ["/pl", "cp", "d4", "d5", "d6", "d7", "/q7", "gnd", "ds", "d0", "d1", "d2", "d3", "q7", "cp_inh", "vcc"];
const CD4017 = ["q5", "q1", "q0", "q2", "q6", "q7", "q3", "gnd", "q8", "q4", "q9", "co", "clkinh", "clk", "reset", "vcc"];
const LS161 = ["/clr", "clk", "a", "b", "c", "d", "enp", "gnd", "rco", "qd", "qc", "qb", "qa", "/load", "ent", "vcc"];
const HC74 = ["clr1_n", "d1", "clk1", "pre1_n", "q1", "q1_n", "gnd", "q2_n", "q2", "pre2_n", "clk2", "d2", "clr2_n", "vcc"];
const LS173 = ["m", "n", "q1", "q2", "q3", "q4", "clk", "gnd", "/clr", "d1", "d2", "d3", "d4", "g1", "g2", "vcc"];

/** `n` rising-and-falling pulses of port B bit `bit`, the other bits at `base`. */
const pulses = (bit: number, n: number, base = 0) => Array.from({ length: n }, () => [base | (1 << bit), base]).flat();

interface Case {
  name: string;
  circuit: SimCircuit;
  keys: string[];
  /** The record after step 1. */
  first: Record<string, number>;
  /** Each change after it: the write that makes it, classic's recorded step, the record. */
  edges: Array<[write: number, classic: number, record: Record<string, number>]>;
  /** The record both engines end on, hand-derived from the writes. */
  end: Record<string, number>;
}

// 595: SER on D11 (bit 3), SRCLK on D12 (bit 4), RCLK on D8 (bit 0); shifts 1, 0, 1, 1 (QA the newest) then latches: 0b1011.
const SER = 1 << 3;
const SRCLK = 1 << 4;
const shiftIn = (bits: number[]) => bits.flatMap((b) => [b ? SER : 0, (b ? SER : 0) | SRCLK, b ? SER : 0]);

const CASES: Case[] = [
  {
    name: "74hc595",
    circuit: board([...shiftIn([1, 0, 1, 1]), 1, 0], "74hc595", HC595, [
      ...POWER, ["5v", "/srclr"], ["gnd", "/oe"], ["d11", "ser"], ["d12", "srclk"], ["d8", "rclk"],
    ]),
    keys: ["shift", "latch"],
    first: { shift: 0, latch: 0 },
    // (write, classic step, record): SRCLK rises at writes 1, 4, 7, 10, RCLK at 12.
    edges: [
      [1, 2, { shift: 1, latch: 0 }],
      [4, 10, { shift: 2, latch: 0 }],
      [7, 18, { shift: 5, latch: 0 }],
      [10, 26, { shift: 11, latch: 0 }],
      [12, 31, { shift: 11, latch: 11 }],
    ],
    end: { shift: 0b1011, latch: 0b1011 },
  },
  {
    // D0-D7 wired to 0xB2; /PL (D8) low then high loads it, three CP (D9) pulses with DS low shift it to 0x90.
    name: "74hc165",
    circuit: board([1, 0, 1, ...pulses(1, 3, 1)], "74hc165", HC165, [
      ...POWER, ["gnd", "cp_inh"], ["gnd", "ds"], ["gnd", "d0"], ["5v", "d1"], ["gnd", "d2"], ["gnd", "d3"],
      ["5v", "d4"], ["5v", "d5"], ["gnd", "d6"], ["5v", "d7"], ["d8", "/pl"], ["d9", "cp"],
    ]),
    // P0-IC: with classic's clock and load histories, CP's and /PL's levels at the last evaluation.
    keys: ["shift", "lastClk", "lastLoad"],
    first: { shift: 178, lastClk: 0, lastLoad: 1 },
    // /PL falls at write 1 and rises at 2; CP rises at 3, 5, 7 and falls after each.
    edges: [
      [1, 2, { shift: 178, lastClk: 0, lastLoad: 0 }],
      [2, 5, { shift: 178, lastClk: 0, lastLoad: 1 }],
      [3, 7, { shift: 100, lastClk: 1, lastLoad: 1 }],
      [4, 10, { shift: 100, lastClk: 0, lastLoad: 1 }],
      [5, 12, { shift: 200, lastClk: 1, lastLoad: 1 }],
      [6, 15, { shift: 200, lastClk: 0, lastLoad: 1 }],
      [7, 18, { shift: 144, lastClk: 1, lastLoad: 1 }],
      [8, 21, { shift: 144, lastClk: 0, lastLoad: 1 }],
    ],
    end: { shift: 0x90, lastClk: 0, lastLoad: 1 },
  },
  {
    name: "cd4017",
    circuit: board(pulses(0, 4), "cd4017", CD4017, [...POWER, ["gnd", "clkinh"], ["d8", "clk"], ["gnd", "reset"]]),
    keys: ["count"],
    first: { count: 1 },
    // CLK rises at writes 2, 4, 6 (write 0's rise is inside step 1's record).
    edges: [
      [2, 5, { count: 2 }],
      [4, 10, { count: 3 }],
      [6, 15, { count: 4 }],
    ],
    end: { count: 4 },
  },
  {
    // RESET on its own Q5, pulses far slower than the chip: the fifth resets it, pulses six and seven leave 2.
    name: "cd4017 reset by its own Q5",
    circuit: board(pulses(0, 7), "cd4017", CD4017, [...POWER, ["gnd", "clkinh"], ["d8", "clk"], ["u.q5", "reset"]]),
    keys: ["count"],
    first: { count: 1 },
    // CLK rises at writes 2, 4, ... 12; the rise at write 8 reaches Q5 and resets.
    edges: [
      [2, 5, { count: 2 }],
      [4, 10, { count: 3 }],
      [6, 15, { count: 4 }],
      [8, 21, { count: 0 }],
      [10, 26, { count: 1 }],
      [12, 31, { count: 2 }],
    ],
    end: { count: 2 },
  },
  {
    // A-D on 0, 1, 0, 1 (10): /LOAD (D9) low over one clock loads 10, three more count to 13.
    name: "74ls161",
    circuit: board([2, 0, 1, 0, 2, ...pulses(0, 3, 2)], "74ls161", LS161, [
      ...POWER, ["5v", "/clr"], ["5v", "enp"], ["5v", "ent"], ["gnd", "a"], ["5v", "b"], ["gnd", "c"], ["5v", "d"],
      ["d8", "clk"], ["d9", "/load"],
    ]),
    keys: ["count"],
    first: { count: 0 },
    // The loading clock rises at write 2, the counting clocks at writes 5, 7, 9.
    edges: [
      [2, 5, { count: 10 }],
      [5, 12, { count: 11 }],
      [7, 18, { count: 12 }],
      [9, 23, { count: 13 }],
    ],
    end: { count: 13 },
  },
  {
    // FF1 toggles on CLK1 (D8, D1 = /Q1); FF2 is clocked by /Q1 and toggles too: a two-bit ripple counter. Both /CLR
    // sit on D9, low until the first write, so /Q1's rise at power-up clocks nothing; three pulses count to 3.
    name: "74hc74",
    circuit: board([2, ...pulses(0, 3, 2)], "74hc74", HC74, [
      ...POWER, ["d9", "clr1_n"], ["5v", "pre1_n"], ["d9", "clr2_n"], ["5v", "pre2_n"],
      ["d8", "clk1"], ["u.q1_n", "d1"], ["u.q1_n", "clk2"], ["u.q2_n", "d2"],
    ]),
    keys: ["q1", "q1n", "q2"],
    first: { q1: 0, q1n: 1, q2: 0 },
    // CLK1 rises at writes 1, 3, 5.
    edges: [
      [1, 2, { q1: 1, q1n: 0, q2: 0 }],
      [3, 7, { q1: 0, q1n: 1, q2: 1 }],
      [5, 12, { q1: 1, q1n: 0, q2: 1 }],
    ],
    end: { q1: 1, q1n: 0, q2: 1 },
  },
  {
    // D1-D4 on D9-D12: 1, 1, 0, 1 and a CLK (D8) pulse, then 0, 1, 0, 0 and another.
    name: "74ls173",
    circuit: board([0b10110, 0b10111, 0b10110, 0b00100, 0b00101, 0b00100, 0], "74ls173", LS173, [
      ...POWER, ["gnd", "m"], ["gnd", "n"], ["gnd", "/clr"], ["gnd", "g1"], ["gnd", "g2"],
      ["d8", "clk"], ["d9", "d1"], ["d10", "d2"], ["d11", "d3"], ["d12", "d4"],
    ]),
    keys: ["q1", "q2", "q3", "q4"],
    first: { q1: 0, q2: 0, q3: 0, q4: 0 },
    // CLK rises at writes 1 and 4.
    edges: [
      [1, 2, { q1: 1, q2: 1, q3: 0, q4: 1 }],
      [4, 10, { q1: 0, q2: 1, q3: 0, q4: 0 }],
    ],
    end: { q1: 0, q2: 1, q3: 0, q4: 0 },
  },
];

const writeStep = (i: number): number => physicalStep(3 + 4003 * i);

beforeAll(async () => {
  await initCore();
});

describe("getIcState on the core vs classic (W4AVR-47)", () => {
  for (const c of CASES) {
    it(`${c.name}: the core's record changes on each write's own step, classic's on its recorded step`, () => {
      const steps = 45;
      const classic = new SimEngine();
      classic.load(c.circuit);
      const core = new CoreEngine();
      core.load(c.circuit);
      const pick = (st: Record<string, number> | undefined) => Object.fromEntries(c.keys.map((k) => [k, st?.[k]]));
      // EDGEIC5: both engines run a board's first cycle AVR_START_UP_S after the load. The steps are the sketch's own
      // time, after an unrecorded lead of whole steps that covers the start-up.
      const lead = Math.ceil(AVR_START_UP_S / H);
      for (let i = 1; i <= lead; i++) {
        classic.step(H);
        core.advance(i * H);
      }
      const records: { classic: string[]; core: string[] } = { classic: [], core: [] };
      for (let k = 1; k <= steps; k++) {
        classic.step(H);
        core.advance((lead + k) * H);
        const coreState = core.getIcState("u");
        expect(Object.keys(coreState ?? {}), `${c.name}: the core's keys`).toEqual(c.keys);
        records.core.push(JSON.stringify(coreState));
        records.classic.push(JSON.stringify(pick(classic.getIcState("u"))));
      }
      expectEdges(records.classic, records.core, [[1, 1, c.first], ...c.edges.map(([i, at, record]): Edge => [writeStep(i), at, record])]);
      expect(core.getIcState("u")).toEqual(c.end);
    });
  }
});
