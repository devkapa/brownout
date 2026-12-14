/**
 * Clocked ICs downstream of other clocked ICs see the levels those chips
 * change to in the middle of an MCU step, in time order (EDGEIC), and the
 * EEPROMs replay an MCU's /WE pulses.
 *
 * The solver sees an MCU's pins only as they stand at the end of each MCU
 * step (up to 100 us), so chips clocked by the MCU replay its cycle-stamped
 * edges (mcu-clocked-ics). Two gaps remained:
 *
 * 1. The 28C16 and 28C256 read /WE once per solve, so a write pulse of a few
 *    microseconds from digitalWrite(LOW) then digitalWrite(HIGH) was almost
 *    always missed and most bytes were never written.
 * 2. A chip whose input is another chip's output read that input at its
 *    solved level, from before the step. In a 74HC595 chain the far chip's
 *    SER is the near chip's QH', which moves on every replayed SRCLK edge,
 *    so only the near chip shifted the right bits. An EEPROM addressed by
 *    595s saw the address from before the latch pulse.
 *
 * Fixtures are the .ino files beside them, built with arduino-cli 1.4.1
 * (arduino:avr 1.8.7, `arduino-cli compile --fqbn arduino:avr:uno`).
 */
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { AVR_START_UP_S } from "../../../src/sim/engine/arduino.js";
import { HeadlessRunner } from "../../../src/host/headless.js";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const fixture = (name: string): string => readFileSync(join(__dirname, "__fixtures__", name), "utf-8");
const CASCADE_HEX = fixture("cascade_595.hex");
const WE_PULSE_HEX = fixture("eeprom_we_pulse.hex");
const PROGRAMMER_HEX = fixture("eeprom_programmer.hex");

const HC595_PINS = ["qb", "qc", "qd", "qe", "qf", "qg", "qh", "gnd", "qh2", "/srclr", "srclk", "rclk", "/oe", "ser", "qa", "vcc"];
const OUTPUTS = ["qa", "qb", "qc", "qd", "qe", "qf", "qg", "qh"];
const PINS_28C16 = ["a7", "a6", "a5", "a4", "a3", "a2", "a1", "a0", "io0", "io1", "io2", "gnd", "io3", "io4", "io5", "io6", "io7", "/ce", "a10", "/oe", "/we", "a9", "a8", "vcc"];
const PINS_28C256 = ["a14", "a12", "a7", "a6", "a5", "a4", "a3", "a2", "a1", "a0", "io0", "io1", "io2", "gnd", "io3", "io4", "io5", "io6", "io7", "/ce", "a10", "/oe", "a11", "a9", "a8", "a13", "/we", "vcc"];

const wire = (from: string, fromPin: string, to: string, toPin: string): Wire => ({ from_component: from, from_pin: fromPin, to_component: to, to_pin: toPin });
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((pin) => ({ id: pin })), params: params as Component["params"] });
const uno = (hex: string): Component => ({ id: "uno", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((pin) => ({ id: pin.id })), params: { vcc: 5, hex, usb_power: 1 } });

/** The byte on QA (bit 0) to QH (bit 7). */
function outputs(engine: SimEngine, id: string): number {
  return OUTPUTS.reduce((byte, pin, bit) => byte | ((engine.digitalState[`${id}/${pin}`] ?? 0) << bit), 0);
}

/** `durationS` of the sketch's own time: the board's cycle 0 runs AVR_START_UP_S after the load (EDGEIC5). */
function runFixed(circuit: SimCircuit, h: number, durationS: number): SimEngine {
  const engine = new SimEngine();
  engine.load(circuit);
  const steps = Math.round((AVR_START_UP_S + durationS) / h);
  for (let i = 0; i < steps; i++) engine.step(h);
  return engine;
}

/** A 74HC595 on the Uno's 5 V with /SRCLR high and /OE low. */
function chipWires(u: string): Wire[] {
  return [wire("uno", "5v", u, "vcc"), wire("uno", "gnd", u, "gnd"), wire("uno", "5v", u, "/srclr"), wire("uno", "gnd", u, "/oe")];
}

/**
 * `n` 74HC595s in a chain on cascade_595.hex: D11 SER into u1, each chip's
 * QH' into the next chip's SER, D12 on every SRCLK and D8 on every RCLK.
 */
function cascadeBoard(n: number): SimCircuit {
  const ids = Array.from({ length: n }, (_, i) => `u${i + 1}`);
  return {
    components: [uno(CASCADE_HEX), ...ids.map((id) => part(id, "74hc595", HC595_PINS))],
    wires: [
      ...ids.flatMap(chipWires),
      wire("uno", "d11", "u1", "ser"),
      ...ids.slice(1).map((id, i) => wire(ids[i]!, "qh2", id, "ser")),
      ...ids.map((id) => wire("uno", "d12", id, "srclk")),
      ...ids.map((id) => wire("uno", "d8", id, "rclk")),
    ],
  };
}

/**
 * eeprom_we_pulse.hex on a 28C16 or 28C256: A0-A2 on D10-D12, IO0-IO7 on
 * D2-D9, /WE on D13 with a 10k pull-up, /CE low, /OE high, the other address
 * pins low. The 28C256's software data protection is bypassed so plain
 * writes land. Without the pull-up /WE floats low until setup() drives it,
 * and its rise latches a garbage byte whose write cycle then swallows the
 * sketch's first pulse (the models have no power-on write inhibit).
 */
function wePulseBoard(kind: "28c16" | "28c256"): SimCircuit {
  const pins = kind === "28c16" ? PINS_28C16 : PINS_28C256;
  const addrBits = kind === "28c16" ? 11 : 15;
  const params: Record<string, number> = kind === "28c256" ? { sdpBypass: 1 } : {};
  return {
    components: [uno(WE_PULSE_HEX), part("rom", kind, pins, params), part("r_we", "resistor", ["a", "b"], { resistance: 10e3 })],
    wires: [
      wire("uno", "5v", "r_we", "a"),
      wire("r_we", "b", "rom", "/we"),
      wire("uno", "5v", "rom", "vcc"),
      wire("uno", "gnd", "rom", "gnd"),
      wire("uno", "gnd", "rom", "/ce"),
      wire("uno", "5v", "rom", "/oe"),
      wire("uno", "d13", "rom", "/we"),
      ...[0, 1, 2].map((bit) => wire("uno", `d${10 + bit}`, "rom", `a${bit}`)),
      ...Array.from({ length: addrBits - 3 }, (_, i) => wire("uno", "gnd", "rom", `a${i + 3}`)),
      ...Array.from({ length: 8 }, (_, bit) => wire("uno", `d${2 + bit}`, "rom", `io${bit}`)),
    ],
  };
}

const WE_PULSE_DATA = [0x3c, 0xa5, 0x0f, 0xf0, 0x81, 0x7e, 0x55, 0xaa];

/** The image a run wrote (takeEepromUpdates hands out each written image once); empty if nothing was written. */
function eepromBytes(engine: SimEngine, id: string): Uint8Array {
  return engine.takeEepromUpdates()[id] ?? new Uint8Array();
}

describe("28C16 and 28C256 written by an Arduino's digitalWrite() /WE pulses", () => {
  for (const kind of ["28c16", "28c256"] as const) {
    it(`${kind}: every byte of eeprom_we_pulse lands, stepping 100 us`, () => {
      const engine = runFixed(wePulseBoard(kind), 100e-6, 0.11);
      const bytes = eepromBytes(engine, "rom");
      expect([...bytes.subarray(0, 8)]).toEqual(WE_PULSE_DATA);
      // Nothing else was written.
      expect(bytes.length).toBe(kind === "28c16" ? 2048 : 32768);
      expect(bytes.subarray(8).every((b) => b === 0xff)).toBe(true);
    });
  }

  it("28c16: every byte lands under the host's adaptive stepping", () => {
    const runner = new HeadlessRunner();
    runner.load(wePulseBoard("28c16"));
    runner.run({ durationS: AVR_START_UP_S + 0.11 });
    expect([...eepromBytes(runner.engine, "rom").subarray(0, 8)]).toEqual(WE_PULSE_DATA);
  });
});

describe("74HC595 chains clocked by shiftOut()", () => {
  // cascade_595 shifts 0xB2, 0x5C, 0xE1 MSB first and latches once: the
  // last byte sits in the near chip and each earlier one a chip further on.
  for (const [h, label] of [[100e-6, "100 us"], [20e-6, "20 us"]] as const) {
    it(`two chips hold 0xE1 and 0x5C, stepping ${label}`, () => {
      const engine = runFixed(cascadeBoard(2), h, 5e-3);
      expect([outputs(engine, "u1"), outputs(engine, "u2")].map((b) => b.toString(16))).toEqual(["e1", "5c"]);
      expect(engine.getIcState("u2")?.shift).toBe(0x5c);
    });

    it(`three chips hold 0xE1, 0x5C and 0xB2, stepping ${label}`, () => {
      const engine = runFixed(cascadeBoard(3), h, 5e-3);
      expect([outputs(engine, "u1"), outputs(engine, "u2"), outputs(engine, "u3")].map((b) => b.toString(16))).toEqual(["e1", "5c", "b2"]);
    });
  }

  it("the chain is order-independent: the far chip listed first still sees the near chip's QH'", () => {
    const circuit = cascadeBoard(3);
    const [board, ...chips] = circuit.components;
    const engine = runFixed({ ...circuit, components: [board!, ...chips.reverse()] }, 100e-6, 5e-3);
    expect([outputs(engine, "u1"), outputs(engine, "u2"), outputs(engine, "u3")].map((b) => b.toString(16))).toEqual(["e1", "5c", "b2"]);
  });

  it("three chips under the host's adaptive stepping", () => {
    const runner = new HeadlessRunner();
    runner.load(cascadeBoard(3));
    runner.run({ durationS: AVR_START_UP_S + 5e-3 });
    expect([outputs(runner.engine, "u1"), outputs(runner.engine, "u2"), outputs(runner.engine, "u3")].map((b) => b.toString(16))).toEqual(["e1", "5c", "b2"]);
  });
});

/**
 * eeprom_programmer.hex: two 595s (u-lo near, u-hi far) address a 28C16
 * (u-lo QA-QH -> A0-A7, u-hi QA-QC -> A8-A10, u-hi QH -> /OE), D5-D12 drive
 * IO0-IO7 and D13 /WE, /CE low.
 */
function programmerBoard(): SimCircuit {
  return {
    components: [uno(PROGRAMMER_HEX), part("u-lo", "74hc595", HC595_PINS), part("u-hi", "74hc595", HC595_PINS), part("rom", "28c16", PINS_28C16)],
    wires: [
      ...chipWires("u-lo"),
      ...chipWires("u-hi"),
      wire("uno", "d2", "u-lo", "ser"),
      wire("u-lo", "qh2", "u-hi", "ser"),
      wire("uno", "d3", "u-lo", "srclk"),
      wire("uno", "d3", "u-hi", "srclk"),
      wire("uno", "d4", "u-lo", "rclk"),
      wire("uno", "d4", "u-hi", "rclk"),
      wire("uno", "5v", "rom", "vcc"),
      wire("uno", "gnd", "rom", "gnd"),
      wire("uno", "gnd", "rom", "/ce"),
      wire("uno", "d13", "rom", "/we"),
      wire("u-hi", "qh", "rom", "/oe"),
      ...OUTPUTS.map((pin, bit) => wire("u-lo", pin, "rom", `a${bit}`)),
      ...OUTPUTS.slice(0, 3).map((pin, bit) => wire("u-hi", pin, "rom", `a${8 + bit}`)),
      ...Array.from({ length: 8 }, (_, bit) => wire("uno", `d${5 + bit}`, "rom", `io${bit}`)),
    ],
  };
}

const DIGITS = [0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f, 0x77, 0x7c, 0x39, 0x5e, 0x79, 0x71];

/** The image eeprom_programmer writes: 0-15, 0x100-0x10F reversed, 0x7F0-0x7FF with bit 7 set; the rest erased. */
function programmerImage(): Uint8Array {
  const image = new Uint8Array(2048).fill(0xff);
  DIGITS.forEach((d, i) => {
    image[i] = d;
    image[0x100 + i] = DIGITS[15 - i]!;
    image[0x7f0 + i] = d | 0x80;
  });
  return image;
}

describe("an EEPROM programmer: shiftOut() address through two 595s, digitalWrite() data and /WE", () => {
  it("writes the whole image and leaves the 595s on the last address", () => {
    const engine = runFixed(programmerBoard(), 100e-6, 0.52);
    const bytes = eepromBytes(engine, "rom");
    const want = programmerImage();
    const wrong = [...want.keys()].filter((a) => bytes[a] !== want[a]).map((a) => `${a.toString(16)}:${bytes[a]!.toString(16)}`);
    expect(wrong).toEqual([]);
    // setAddress(0x2A5, false): u-lo holds 0xA5; u-hi holds 0x02 | 0x80 (/OE high).
    expect([outputs(engine, "u-lo"), outputs(engine, "u-hi")].map((b) => b.toString(16))).toEqual(["a5", "82"]);
  });
});

// ── Other chains the same mechanism covers, on hand-assembled programs ───────
// Opcodes from the AVR instruction set manual; the Uno's D8-D12 are PB0-PB4.
const DDRB = 0x04;
const PORTB = 0x05;
const avr = {
  ldi: (d: number, k: number) => 0xe000 | ((k & 0xf0) << 4) | ((d - 16) << 4) | (k & 0x0f),
  out: (a: number, r: number) => 0xb800 | ((a & 0x30) << 5) | (r << 4) | (a & 0x0f),
  sbi: (a: number, bit: number) => 0x9a00 | (a << 3) | bit,
  cbi: (a: number, bit: number) => 0x9800 | (a << 3) | bit,
  /** An rjmp to itself, so the program halts there. */
  halt: 0xcfff,
};

/** Intel HEX for a list of 16-bit program words, from address 0. */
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

/** DDRB and PORTB set, then `body`, then a halt: every edge lands inside the first MCU step. */
const program = (ddrb: number, portb: number, body: number[]): string =>
  intelHex([avr.ldi(16, ddrb), avr.out(DDRB, 16), avr.ldi(16, portb), avr.out(PORTB, 16), ...body, avr.halt]);
const pulses = (bit: number, n: number): number[] => Array.from({ length: n }, () => [avr.sbi(PORTB, bit), avr.cbi(PORTB, bit)]).flat();

const LS161_PINS = ["/clr", "clk", "a", "b", "c", "d", "enp", "gnd", "/load", "ent", "qd", "qc", "qb", "qa", "rco", "vcc"];
const HC74_PINS = ["clr1_n", "d1", "clk1", "pre1_n", "q1", "q1_n", "gnd", "q2_n", "q2", "pre2_n", "clk2", "d2", "clr2_n", "vcc"];
const HC165_PINS = ["/pl", "cp", "d4", "d5", "d6", "d7", "/q7", "gnd", "q7", "ds", "d0", "d1", "d2", "d3", "cp_inh", "vcc"];

describe("other chains of MCU-clocked chips", () => {
  it("two 74LS161s in a synchronous cascade (RCO into the next ENT and ENP) count 20 clock pulses of one MCU step", () => {
    // D12 (PB4) clocks both counters; u1's RCO enables u2. 20 = 0x14: u1 shows 4, u2 1.
    const hex = program(1 << 4, 0, pulses(4, 20));
    const power = (u: string) => [wire("uno", "5v", u, "vcc"), wire("uno", "gnd", u, "gnd"), wire("uno", "5v", u, "/clr"), wire("uno", "5v", u, "/load"), wire("uno", "d12", u, "clk"), ...["a", "b", "c", "d"].map((p) => wire("uno", "gnd", u, p))];
    const engine = runFixed({
      components: [uno(hex), part("u1", "74ls161", LS161_PINS), part("u2", "74ls161", LS161_PINS)],
      wires: [...power("u1"), ...power("u2"), wire("uno", "5v", "u1", "enp"), wire("uno", "5v", "u1", "ent"), wire("u1", "rco", "u2", "ent"), wire("u1", "rco", "u2", "enp")],
    }, 100e-6, 1e-3);
    expect([engine.getIcState("u1")?.count, engine.getIcState("u2")?.count]).toEqual([4, 1]);
  });

  it("a 74HC74 ripple stage clocked by another chip's Q (no MCU pin of its own) toggles on every rise inside the step", () => {
    // u1's first flip-flop toggles on D12 (D1 = /Q1); u2's toggles on u1's Q1. Six pulses: u1 rises three times, so u2 ends high.
    const hex = program(1 << 4, 0, pulses(4, 6));
    const ff = (u: string) => [wire("uno", "5v", u, "vcc"), wire("uno", "gnd", u, "gnd"), wire("uno", "5v", u, "clr1_n"), wire("uno", "5v", u, "pre1_n"), wire(u, "q1_n", u, "d1")];
    const engine = runFixed({
      components: [uno(hex), part("u1", "74hc74", HC74_PINS), part("u2", "74hc74", HC74_PINS)],
      wires: [...ff("u1"), ...ff("u2"), wire("uno", "d12", "u1", "clk1"), wire("u1", "q1", "u2", "clk1")],
    }, 100e-6, 1e-3);
    expect([engine.getIcState("u1")?.q1, engine.getIcState("u2")?.q1]).toEqual([0, 1]);
  });

  it("a 74HC165 loads a byte a 74HC595 latched earlier in the same MCU step", () => {
    // 0xB2 MSB first into the 595 (SER D11 = PB3, SRCLK D12 = PB4), RCLK (D8 = PB0) pulse, then /PL (D9 = PB1) low and high.
    const bits = [1, 0, 1, 1, 0, 0, 1, 0];
    const body = [
      ...bits.flatMap((bit) => [bit ? avr.sbi(PORTB, 3) : avr.cbi(PORTB, 3), avr.sbi(PORTB, 4), avr.cbi(PORTB, 4)]),
      avr.sbi(PORTB, 0), avr.cbi(PORTB, 0),
      avr.cbi(PORTB, 1), avr.sbi(PORTB, 1),
    ];
    const hex = program(0b11111, 1 << 1, body);
    const engine = runFixed({
      components: [uno(hex), part("sr", "74hc595", HC595_PINS), part("pi", "74hc165", HC165_PINS)],
      wires: [
        ...chipWires("sr"),
        wire("uno", "d11", "sr", "ser"), wire("uno", "d12", "sr", "srclk"), wire("uno", "d8", "sr", "rclk"),
        wire("uno", "5v", "pi", "vcc"), wire("uno", "gnd", "pi", "gnd"), wire("uno", "gnd", "pi", "cp_inh"), wire("uno", "gnd", "pi", "ds"),
        wire("uno", "d9", "pi", "/pl"), wire("uno", "d10", "pi", "cp"),
        ...OUTPUTS.map((pin, bit) => wire("sr", pin, "pi", `d${bit}`)),
      ],
    }, 100e-6, 1e-3);
    expect(engine.getIcState("pi")?.shift?.toString(16)).toBe("b2");
  });
});

// EDGEIC3: 28C16/28C256 write timing against the datasheets (Atmel AT28C16 doc 0540B p.2 "Byte Write"; AT28C256 doc
// 0006M sec 4.2 "Byte Write"): the address is latched on the later falling edge of /WE or /CE, the data on the first
// rising edge, and the write cycle (tWC) runs from that rising edge.
const DDRD = 0x0a;
const PORTD = 0x0b;
const avr3 = {
  ...avr,
  /** sbiw r24, 1 */
  sbiwR24: 0x9701,
  /** brne back to the sbiw just before it */
  brneBack1: 0xf7f1,
};
/** A busy wait of 4n + 1 cycles (ldi r24/r25, then sbiw/brne n times). */
const wait = (n: number): number[] => [avr3.ldi(24, n & 0xff), avr3.ldi(25, (n >> 8) & 0xff), avr3.sbiwR24, avr3.brneBack1];
/** PORTB/DDRB: A0-A2 (D8-D10) low and /WE (D13) high, driven; DDRD = IO0-IO5 (D2-D7); 6 ms of quiet, then `body`, then a halt. */
const writerHex = (body: number[]): string =>
  intelHex([
    // PORTB before DDRB, so /WE goes from its pull-up straight to driven high, without a pulse.
    avr.ldi(16, 0x20), avr.out(PORTB, 16), avr.ldi(16, 0x27), avr.out(DDRB, 16),
    avr.ldi(16, 0), avr.out(PORTD, 16), avr.ldi(16, 0xfc), avr.out(DDRD, 16),
    ...wait(24000),
    ...body,
    avr.halt,
  ]);
/** One /WE-controlled byte write: data (6 bits on IO0-IO5) and address set with /WE high, then /WE low and high (8 cycles). */
const weWrite = (addr: number, data: number): number[] => [
  avr.ldi(16, (data & 0x3f) << 2), avr.out(PORTD, 16), avr.ldi(16, 0x20 | (addr & 7)), avr.out(PORTB, 16),
  avr.cbi(PORTB, 5), avr.sbi(PORTB, 5),
];

/** A 28C16/28C256 with A0-A2 on D8-D10, IO0-IO5 on D2-D7 (IO6, IO7 low), /WE on D13 (10k pull-up), /CE low, /OE high. */
function writerBoard(kind: "28c16" | "28c256", hex: string): SimCircuit {
  const pins = kind === "28c16" ? PINS_28C16 : PINS_28C256;
  const addrBits = kind === "28c16" ? 11 : 15;
  const params: Record<string, number> = kind === "28c256" ? { sdpBypass: 1 } : {};
  return {
    components: [uno(hex), part("rom", kind, pins, params), part("r_we", "resistor", ["a", "b"], { resistance: 10e3 })],
    wires: [
      wire("uno", "5v", "r_we", "a"), wire("r_we", "b", "rom", "/we"),
      wire("uno", "5v", "rom", "vcc"), wire("uno", "gnd", "rom", "gnd"),
      wire("uno", "gnd", "rom", "/ce"), wire("uno", "5v", "rom", "/oe"), wire("uno", "d13", "rom", "/we"),
      ...[0, 1, 2].map((bit) => wire("uno", `d${8 + bit}`, "rom", `a${bit}`)),
      ...Array.from({ length: addrBits - 3 }, (_, i) => wire("uno", "gnd", "rom", `a${i + 3}`)),
      ...Array.from({ length: 6 }, (_, bit) => wire("uno", `d${2 + bit}`, "rom", `io${bit}`)),
      wire("uno", "gnd", "rom", "io6"), wire("uno", "gnd", "rom", "io7"),
    ],
  };
}

describe("28C16 and 28C256 write timing (EDGEIC3)", () => {
  for (const kind of ["28c16", "28c256"] as const) {
    it(`${kind}: the address is latched on the falling edge of /WE, not the rising edge`, () => {
      // Data 0x15 at address 0; /WE falls; A0 rises 125 ns later (after tAH = 50 ns) while /WE is low; /WE rises.
      const hex = writerHex([
        avr.ldi(16, 0x15 << 2), avr.out(PORTD, 16),
        avr.cbi(PORTB, 5), avr.sbi(PORTB, 0), avr.sbi(PORTB, 5),
      ]);
      const engine = runFixed(writerBoard(kind, hex), 100e-6, kind === "28c16" ? 8e-3 : 18e-3);
      const bytes = eepromBytes(engine, "rom");
      expect([bytes[0], bytes[1]]).toEqual([0x15, 0xff]);
    });
  }

  it("28c16: the write cycle runs from the /WE pulse, so writes tWC + 20 us apart all land, and writes tWC - 20 us apart land every other one", () => {
    // tWC = 0.5 ms (EEPROM_T_WC). A write is 8 cycles; wait(2078) is 8313: one write every 8321 cycles = 520.06 us.
    // 70 us steps, so the pulses fall at every phase of a step.
    const apart = (n: number) => writerHex(Array.from({ length: 8 }, (_, i) => [...weWrite(i, 0x10 + i), ...wait(n)]).flat());
    const slow = eepromBytes(runFixed(writerBoard("28c16", apart(2078)), 70e-6, 12e-3), "rom");
    expect([...slow.subarray(0, 8)]).toEqual([0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17]);
    // 7681 cycles = 480.06 us apart: each write lands while the one before is still in its cycle, so it is ignored.
    const fast = eepromBytes(runFixed(writerBoard("28c16", apart(1918)), 70e-6, 12e-3), "rom");
    expect([...fast.subarray(0, 8)]).toEqual([0x10, 0xff, 0x12, 0xff, 0x14, 0xff, 0x16, 0xff]);
  });
});

describe("rings of MCU-clocked chips (EDGEIC3)", () => {
  // Two 74HC74 flip-flops in a ring, a 2-bit Johnson counter: u1.D = u2./Q, u2.D = u1.Q, both clocked by D12 (PB4).
  // From (0, 0) the state runs (1, 0), (1, 1), (0, 1), (0, 0): each chip's D is the other's output from before the edge.
  for (const n of [5, 6, 7]) {
    it(`two 74HC74s in a ring step through ${n} clock pulses of one MCU step`, () => {
      const hex = program(1 << 4, 0, pulses(4, n));
      const ff = (u: string) => [wire("uno", "5v", u, "vcc"), wire("uno", "gnd", u, "gnd"), wire("uno", "5v", u, "clr1_n"), wire("uno", "5v", u, "pre1_n"), wire("uno", "d12", u, "clk1")];
      const engine = runFixed({
        components: [uno(hex), part("u1", "74hc74", HC74_PINS), part("u2", "74hc74", HC74_PINS)],
        wires: [...ff("u1"), ...ff("u2"), wire("u2", "q1_n", "u1", "d1"), wire("u1", "q1", "u2", "d1")],
      }, 100e-6, 1e-3);
      const johnson = [[0, 0], [1, 0], [1, 1], [0, 1]];
      expect([engine.getIcState("u1")?.q1, engine.getIcState("u2")?.q1]).toEqual(johnson[n % 4]);
    });
  }
  // A 74HC595 and a 74HC74 in a ring, a 9-stage Johnson counter: SER = the flip-flop's /Q, D = the 595's QH', both
  // clocked by D12 (PB4), RCLK on D8 (PB0) after the pulses. From zero the ones fill QA..QH, then the flip-flop; the
  // tenth pulse shifts the first zero in.
  for (const [n, byte, q] of [[5, 0x1f, 0], [10, 0xfe, 1]] as const) {
    it(`a 74HC595 and a 74HC74 in a ring step through ${n} clock pulses of one MCU step`, () => {
      const hex = program((1 << 4) | 1, 0, [...pulses(4, n), ...pulses(0, 1)]);
      const engine = runFixed({
        components: [uno(hex), part("u1", "74hc595", HC595_PINS), part("u2", "74hc74", HC74_PINS)],
        wires: [
          ...chipWires("u1"), wire("uno", "d12", "u1", "srclk"), wire("uno", "d8", "u1", "rclk"),
          wire("uno", "5v", "u2", "vcc"), wire("uno", "gnd", "u2", "gnd"), wire("uno", "5v", "u2", "clr1_n"), wire("uno", "5v", "u2", "pre1_n"), wire("uno", "d12", "u2", "clk1"),
          wire("u2", "q1_n", "u1", "ser"), wire("u1", "qh2", "u2", "d1"),
        ],
      }, 100e-6, 1e-3);
      expect([outputs(engine, "u1"), engine.getIcState("u2")?.q1]).toEqual([byte, q]);
    });
  }
});

describe("MCU read-back through a chain within one step (EDGEIC3)", () => {
  it("an Uno shifts 0x80, 0x00 through 595 -> 595, latches, loads a 74HC165 from the far 595 and reads Q7 high in the same step", () => {
    // PB3 (D11) SER, PB4 (D12) SRCLK, PB0 (D8) RCLK, PB1 (D9) /PL, PB2 (D10) reads the 165's Q7; the read is copied to D2 (PD2).
    const bits = [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    const inPinbR17 = 0xb000 | (17 << 4) | 0x03;
    const andiR17x04 = 0x7000 | (1 << 4) | 0x04;
    const outPortdR17 = avr.out(0x0b, 17);
    const hex = intelHex([
      avr.ldi(16, 0x02), avr.out(PORTB, 16), avr.ldi(16, 0x1b), avr.out(DDRB, 16),
      avr.ldi(16, 0x04), avr.out(0x0a, 16),
      ...bits.flatMap((bit) => [bit ? avr.sbi(PORTB, 3) : avr.cbi(PORTB, 3), avr.sbi(PORTB, 4), avr.cbi(PORTB, 4)]),
      avr.sbi(PORTB, 0), avr.cbi(PORTB, 0),
      avr.cbi(PORTB, 1), avr.sbi(PORTB, 1),
      inPinbR17, andiR17x04, outPortdR17,
      avr.halt,
    ]);
    const engine = runFixed({
      components: [uno(hex), part("u1", "74hc595", HC595_PINS), part("u2", "74hc595", HC595_PINS), part("pi", "74hc165", HC165_PINS), part("r_out", "resistor", ["a", "b"], { resistance: 10e3 })],
      wires: [
        ...chipWires("u1"), ...chipWires("u2"),
        wire("uno", "d11", "u1", "ser"), wire("u1", "qh2", "u2", "ser"),
        wire("uno", "d12", "u1", "srclk"), wire("uno", "d12", "u2", "srclk"), wire("uno", "d8", "u1", "rclk"), wire("uno", "d8", "u2", "rclk"),
        wire("uno", "5v", "pi", "vcc"), wire("uno", "gnd", "pi", "gnd"), wire("uno", "gnd", "pi", "cp_inh"), wire("uno", "gnd", "pi", "ds"), wire("uno", "gnd", "pi", "cp"),
        wire("uno", "d9", "pi", "/pl"), wire("pi", "q7", "uno", "d10"),
        wire("u2", "qh", "pi", "d7"), ...[0, 1, 2, 3, 4, 5, 6].map((b) => wire("uno", "gnd", "pi", `d${b}`)),
        wire("uno", "d2", "r_out", "a"), wire("uno", "gnd", "r_out", "b"),
      ],
    }, 100e-6, 1e-3);
    expect([outputs(engine, "u1"), outputs(engine, "u2")]).toEqual([0x00, 0x80]);
    const net = engine.nets.find((n) => n.pins.some(([cid, pid]) => cid === "r_out" && pid === "a"))!;
    expect(engine.getNetV()[net.id]).toBeGreaterThan(4);
  });

  it("an Uno loads two daisy-chained 74HC165s, clocks 9 pulses and reads the first chip's D6 off the last chip's Q7 in the same step", () => {
    // PB1 (D9) /PL and PB4 (D12) CP on both; pa.Q7 -> pb.DS; PB2 (D10) reads pb.Q7, copied to D2 (PD2).
    // pa holds D6 = 1 and D7 = 0: the first pulse puts pa's D6 on pa.Q7 and the next eight carry it through pb to
    // pb.Q7, so the read is 1 where pa.Q7 from before the step (0) would read 0.
    const inPinbR17 = 0xb000 | (17 << 4) | 0x03;
    const andiR17x04 = 0x7000 | (1 << 4) | 0x04;
    const hex = intelHex([
      avr.ldi(16, 0x02), avr.out(PORTB, 16), avr.ldi(16, 0x12), avr.out(DDRB, 16),
      avr.ldi(16, 0x04), avr.out(0x0a, 16),
      avr.cbi(PORTB, 1), avr.sbi(PORTB, 1),
      ...pulses(4, 9),
      inPinbR17, andiR17x04, avr.out(0x0b, 17),
      avr.halt,
    ]);
    const chip = (u: string) => [
      wire("uno", "5v", u, "vcc"), wire("uno", "gnd", u, "gnd"), wire("uno", "gnd", u, "cp_inh"),
      wire("uno", "d9", u, "/pl"), wire("uno", "d12", u, "cp"),
      ...[0, 1, 2, 3, 4, 5].map((b) => wire("uno", "gnd", u, `d${b}`)),
    ];
    const engine = runFixed({
      components: [uno(hex), part("pa", "74hc165", HC165_PINS), part("pb", "74hc165", HC165_PINS), part("r_out", "resistor", ["a", "b"], { resistance: 10e3 })],
      wires: [
        ...chip("pa"), ...chip("pb"),
        wire("uno", "5v", "pa", "d6"), wire("uno", "gnd", "pa", "d7"), wire("uno", "gnd", "pb", "d6"), wire("uno", "gnd", "pb", "d7"),
        wire("uno", "gnd", "pa", "ds"),
        wire("pa", "q7", "pb", "ds"), wire("pb", "q7", "uno", "d10"),
        wire("uno", "d2", "r_out", "a"), wire("uno", "gnd", "r_out", "b"),
      ],
    }, 100e-6, 1e-3);
    const net = engine.nets.find((n) => n.pins.some(([cid, pid]) => cid === "r_out" && pid === "a"))!;
    expect(engine.getNetV()[net.id]).toBeGreaterThan(4);
  });
});
