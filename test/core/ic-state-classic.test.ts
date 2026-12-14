/**
 * W4AVR-47: `getIcState` on the core against classic for the clocked ICs a board drives (74hc595 { shift, latch },
 * 74hc165 { shift, lastClk, lastLoad } (P0-IC), cd4017 and 74ls161 { count }, 74hc74 { q1, q1n, q2 }, 74ls173 { q1..q4 }).
 *
 * Which instant each side reports: the core's record after `advance(k h)` holds every edge the board wrote up to
 * k h, at the edge's own cycle; classic stamps a step with the drive state the previous step left, so its record
 * after step k + 1 is the one that holds the same edges (R172 (iv), the one-step MCU lag; arduino-corpus.ts aligns
 * the same way). Each program writes port B once every ~250 us (2.5 steps of 100 us), so no two writes share a
 * step and the aligned records must be equal at every step, not only at the end.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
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
    end: { shift: 0x90, lastClk: 0, lastLoad: 1 },
  },
  {
    name: "cd4017",
    circuit: board(pulses(0, 4), "cd4017", CD4017, [...POWER, ["gnd", "clkinh"], ["d8", "clk"], ["gnd", "reset"]]),
    keys: ["count"],
    end: { count: 4 },
  },
  {
    // RESET on its own Q5, pulses far slower than the chip: the fifth resets it, pulses six and seven leave 2.
    name: "cd4017 reset by its own Q5",
    circuit: board(pulses(0, 7), "cd4017", CD4017, [...POWER, ["gnd", "clkinh"], ["d8", "clk"], ["u.q5", "reset"]]),
    keys: ["count"],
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
    end: { q1: 0, q2: 1, q3: 0, q4: 0 },
  },
];

beforeAll(async () => {
  await initCore();
});

describe("getIcState on the core vs classic (W4AVR-47)", () => {
  for (const c of CASES) {
    it(`${c.name}: the core's record at k h equals classic's after step k + 1, at every step`, () => {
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
      classic.step(H);
      let changes = 0;
      let last = JSON.stringify(core.getIcState("u"));
      for (let k = 1; k <= steps; k++) {
        classic.step(H);
        core.advance((lead + k) * H);
        const coreState = core.getIcState("u");
        expect(Object.keys(coreState ?? {}), `${c.name}: the core's keys`).toEqual(c.keys);
        expect(coreState, `${c.name} at step ${k}`).toEqual(pick(classic.getIcState("u")));
        const now = JSON.stringify(coreState);
        if (now !== last) changes++;
        last = now;
      }
      expect(core.getIcState("u")).toEqual(c.end);
      // The records moved during the run, not only at its end: the per-step check compared changing values.
      expect(changes).toBeGreaterThanOrEqual(2);
    });
  }
});
