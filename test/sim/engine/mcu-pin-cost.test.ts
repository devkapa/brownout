/**
 * What common sketches cost: the solves the engine takes for a second of them, against fixed ceilings. A pin read after
 * a drive has steps solved again (pin-sync.ts), and a sketch that reads nothing back is to pay nothing for that. Twice one
 * did, a display on software I2C and any chip sent a burst every few milliseconds. No reading was wrong: only the count
 * of solves told.
 *
 * Both hosts step a circuit with a board in it by 100 us at most. The engine is also stepped by 1 ms here, as other
 * callers may, and by 20 us, as a fast source in the circuit has it.
 */
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import type { MicrocontrollerCore, PinDriveState } from "../../../src/sim/engine/mcu.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { ScriptedMcu } from "./pin-read-programs.js";

type Op = ConstructorParameters<typeof ScriptedMcu>[0][number];
type Pair = readonly [from: string, to: string];

const BLINK = readFileSync(join(__dirname, "__fixtures__/blink.hex"), "utf-8");
const part = (id: string, kind: string, pins: string, params: Record<string, number> = {}): SimCircuit["components"][number] =>
  ({ id, kind, pins: pins.split(",").map((pin) => ({ id: pin })), params });

function board(parts: SimCircuit["components"], wires: readonly Pair[]): SimCircuit {
  const end = (at: string): [string, string] => at.split(":") as [string, string];
  return {
    components: [{ id: "uno", kind: "arduino_uno", pins: cloneArduinoUnoPins().map(({ id }) => ({ id })), params: { vcc: 5, hex: BLINK, usb_power: 1 } }, ...parts],
    wires: wires.map(([from, to]) => ({ from_component: end(from)[0], from_pin: end(from)[1], to_component: end(to)[0], to_pin: end(to)[1] })),
  };
}

/** One pass of a sketch's loop. `at` puts the next drive or read `us` microseconds after the last. */
type Pass = (at: { drive(us: number, pin: string, state: PinDriveState): void; read(us: number, pin: string): void }, k: number) => void;

/** Bits sent by hand, most significant first, data on one pin and a clock on another. */
const shiftOut = (data: string, clock: string, byte: number): Pass => (at) => {
  for (let bit = 7; bit >= 0; bit--) {
    at.drive(4, data, (byte >> bit) & 1 ? "out-high" : "out-low");
    at.drive(4, clock, "out-high");
    at.drive(4, clock, "out-low");
  }
};

/** A byte of software I2C and its acknowledge clock: a line is pulled low or let go. */
const i2cByte = (byte: number): Pass => (at) => {
  for (let bit = 8; bit >= 0; bit--) {
    at.drive(2, "d2", bit === 0 || (byte >> (bit - 1)) & 1 ? "input" : "out-low");
    at.drive(3, "d3", "input");
    at.drive(5, "d3", "out-low");
  }
};

const PULL_UPS = [part("r1", "resistor", "a,b", { resistance: 4700 }), part("r2", "resistor", "a,b", { resistance: 4700 })];
const i2cModule = (kind: string, params: Record<string, number>) => board([part("m", kind, "gnd,vcc,scl,sda", params), ...PULL_UPS], [
  ["m:vcc", "uno:5v"], ["m:gnd", "uno:gnd"], ["m:sda", "uno:d2"], ["m:scl", "uno:d3"], ["r1:a", "uno:5v"], ["r1:b", "uno:d2"], ["r2:a", "uno:5v"], ["r2:b", "uno:d3"],
]);
const sendsI2c: Pass = (at, k) => {
  at.drive(5, "d2", "out-low");
  at.drive(5, "d3", "out-low");
  for (const byte of [0x78, 0x40, k & 0xff, 0x55, 0xff]) i2cByte(byte)(at, k);
  at.drive(5, "d3", "input");
  at.drive(5, "d2", "input");
};

const SHIFT_REGISTER = part("s", "74hc595", "qb,qc,qd,qe,qf,qg,qh,gnd,qh2,/srclr,srclk,rclk,/oe,ser,qa,vcc");
const SHIFT_WIRES: Pair[] = [
  ["s:vcc", "uno:5v"], ["s:/srclr", "uno:5v"], ["s:gnd", "uno:gnd"], ["s:/oe", "uno:gnd"], ["s:ser", "uno:d11"], ["s:srclk", "uno:d13"], ["s:rclk", "uno:d10"],
];
const DIGITS = ["d2", "d3", "d4", "d5"];
const SEGMENTS = ["a", "b", "c", "d", "e", "f", "g", "dp"];
const DIGIT_PARTS = [
  SHIFT_REGISTER, ...SEGMENTS.map((segment) => part(`r${segment}`, "resistor", "a,b", { resistance: 330 })),
  ...DIGITS.map((pin) => part(`seg_${pin}`, "seg7_cc", "g,f,com,a,b,e,d,com2,c,dp")),
];
const DIGIT_WIRES: Pair[] = [
  ...SHIFT_WIRES, ...SEGMENTS.map((segment, i): Pair => [`s:q${"abcdefgh"[i]}`, `r${segment}:a`]),
  ...DIGITS.flatMap((pin): Pair[] => [[`seg_${pin}:com`, `uno:${pin}`], ...SEGMENTS.map((segment): Pair => [`r${segment}:b`, `seg_${pin}:${segment}`])]),
];
const showsDigit: Pass = (at, k) => {
  at.drive(4, DIGITS[(k + 3) % 4]!, "out-high");
  shiftOut("d11", "d13", [0x3f, 0x06, 0x5b, 0x4f][k % 4]!)(at, k);
  at.drive(4, "d10", "out-high");
  at.drive(4, "d10", "out-low");
  at.drive(4, DIGITS[k % 4]!, "out-low");
};

const ROWS = ["a0", "a1", "a2", "a3"];
const COLUMNS = ["d6", "d7", "d8", "d9"];
const KEYS = ROWS.flatMap((row) => COLUMNS.map((column) => ({ id: `k_${row}_${column}`, row, column })));
const KEY_PARTS = KEYS.map(({ id }, i) => part(id, "push_button", "a,b", { closed: i === 6 ? 1 : 0 }));
const KEY_WIRES = KEYS.flatMap(({ id, row, column }): Pair[] => [[`${id}:a`, `uno:${row}`], [`${id}:b`, `uno:${column}`]]);
/** As the Keypad library does: one column low at a time, let go after its rows are read. */
const scansKeys: Pass = (at) => {
  for (const row of ROWS) at.drive(1, row, "input-pullup");
  for (const column of COLUMNS) {
    at.drive(4, column, "out-low");
    for (const row of ROWS) at.read(4, row);
    at.drive(4, column, "input");
  }
};

interface Sketch {
  name: string;
  circuit: SimCircuit;
  pass: Pass;
  /** The most solves one pass of the loop may add to one a step, once the sketch has run for a while. */
  perPass: number;
  /** What one pass is, where that is not a scan. */
  passIs?: string;
  /** The most it may add while it starts, in its first 50 ms. */
  starting: number;
}

const COUNTER = part("n", "74ls161", "/clr,clk,/load,enp,ent,a,b,c,d,qa,qb,qc,qd,rco,gnd,vcc");
const COUNTER_WIRES: Pair[] = [
  ["n:vcc", "uno:5v"], ["n:gnd", "uno:gnd"], ["n:clk", "uno:d13"],
  ...["/clr", "/load", "enp", "ent"].map((pin): Pair => [`n:${pin}`, "uno:5v"]), ...["a", "b", "c", "d"].map((pin): Pair => [`n:${pin}`, "uno:gnd"]),
];
const clocks: Pass = (at) => { at.drive(4, "d13", "out-high"); at.drive(4, "d13", "out-low"); };

const SKETCHES: readonly Sketch[] = [
  { name: "four 7-segment digits through a 74HC595", circuit: board(DIGIT_PARTS, DIGIT_WIRES), pass: showsDigit, perPass: 0, starting: 1300 },
  {
    name: "a clock pulse to a counter behind a gate",
    circuit: board([part("g", "74ls04", "1a,1y,2a,2y,3a,3y,gnd,4y,4a,5y,5a,6y,6a,vcc"), part("n", "74ls161", "/clr,clk,/load,enp,ent,a,b,c,d,qa,qb,qc,qd,rco,gnd,vcc")], [
      ["g:vcc", "uno:5v"], ["g:gnd", "uno:gnd"], ["g:1a", "uno:d13"], ["g:1y", "n:clk"], ["n:vcc", "uno:5v"], ["n:gnd", "uno:gnd"],
      ...["/clr", "/load", "enp", "ent"].map((pin): Pair => [`n:${pin}`, "uno:5v"]), ...["a", "b", "c", "d"].map((pin): Pair => [`n:${pin}`, "uno:gnd"]),
    ]),
    pass: (at) => { at.drive(4, "d13", "out-high"); at.drive(4, "d13", "out-low"); }, perPass: 0, starting: 230,
  },
  {
    name: "pulses into an RC line",
    circuit: board([part("r", "resistor", "a,b", { resistance: 1000 }), part("c", "capacitor", "a,b", { capacitance: 1e-7 })], [["r:a", "uno:d9"], ["r:b", "c:a"], ["c:b", "uno:gnd"]]),
    pass: (at) => { at.drive(4, "d9", "out-high"); at.drive(200, "d9", "out-low"); }, perPass: 0, starting: 400,
  },
  { name: "an OLED on software I2C", circuit: i2cModule("ssd1306", { address: 0x3c, height: 64 }), pass: sendsI2c, perPass: 0, starting: 0 },
  { name: "a BMP280 on software I2C", circuit: i2cModule("bmp280", { address: 0x77 }), pass: sendsI2c, perPass: 0, starting: 0 },
  {
    name: "a MAX7219 display on software SPI",
    circuit: board([part("m", "max7219", "din,clk,cs,vcc,gnd")], [["m:vcc", "uno:5v"], ["m:gnd", "uno:gnd"], ["m:din", "uno:d11"], ["m:clk", "uno:d13"], ["m:cs", "uno:d10"]]),
    pass: (at, k) => {
      at.drive(4, "d10", "out-low");
      shiftOut("d11", "d13", 1 + (k % 8))(at, k);
      shiftOut("d11", "d13", k & 0xff)(at, k);
      at.drive(4, "d10", "out-high");
    },
    perPass: 0, starting: 1600,
  },
  { name: "a clock pulse to a counter", circuit: board([COUNTER], COUNTER_WIRES), pass: clocks, perPass: 0, starting: 120 },
  {
    // The solver finds these edges, as no replay knows when the wire crosses the counter's threshold.
    name: "a clock pulse to a counter through a wire with a capacitor",
    circuit: board([COUNTER, part("c", "capacitor", "a,b", { capacitance: 1e-10 })], [...COUNTER_WIRES, ["c:a", "uno:d13"], ["c:b", "uno:gnd"]]),
    pass: clocks, perPass: 14, passIs: "pulse", starting: 700,
  },
  { name: "a 4x4 keypad", circuit: board(KEY_PARTS, KEY_WIRES), pass: scansKeys, perPass: 4, starting: 230 },
  {
    name: "a 4x4 keypad beside four 7-segment digits", circuit: board([...DIGIT_PARTS, ...KEY_PARTS], [...DIGIT_WIRES, ...KEY_WIRES]),
    pass: (at, k) => { showsDigit(at, k); scansKeys(at, k); }, perPass: 4, starting: 1500,
  },
];

const SETTLED_S = 0.05;
const MEASURED_S = 0.04;

function solves({ circuit, pass }: Sketch, h: number, periodS: number): { starting: number; perPass: number } {
  const ops: Op[] = [];
  let passes = 0;
  for (let k = 0; k * periodS < SETTLED_S + MEASURED_S; k++) {
    let t = 1e-3 + k * periodS;
    if (t > SETTLED_S) passes++;
    pass({
      drive: (us, pin, state) => void ops.push({ t: t += us * 1e-6, do: "drive", pin, state }),
      read: (us, pin) => void ops.push({ t: t += us * 1e-6, do: "read", pin, kind: "contacts" }),
    }, k);
  }
  const engine = new SimEngine();
  engine.load(circuit);
  (engine as unknown as { state: { arduinos: Map<string, MicrocontrollerCore> } }).state.arduinos.set("uno", new ScriptedMcu(ops, true));
  const added = (durationS: number) => {
    const before = engine.electricalSolveCount;
    const steps = Math.round(durationS / h);
    for (let i = 0; i < steps; i++) engine.step(h);
    return engine.electricalSolveCount - before - steps;
  };
  const starting = added(SETTLED_S);
  return { starting, perPass: Math.ceil(added(MEASURED_S) / passes) };
}

describe("what common sketches cost", () => {
  for (const sketch of SKETCHES) {
    it(`takes one solve a step${sketch.perPass > 0 ? ` and ${sketch.perPass} a ${sketch.passIs ?? "scan"}` : ""} for ${sketch.name}, however often its loop runs`, () => {
      for (const [h, periods] of [[1e-3, [1, 1.2, 1.5, 2, 5, 10, 20]], [1e-4, [1, 1.2, 1.5, 2, 5, 10, 20]], [2e-5, [1.2, 5]]] as const) {
        for (const period of periods) {
          const { starting, perPass } = solves(sketch, h, period * 1e-3);
          const seen = `${h * 1e6} us steps, a pass every ${period} ms: ${starting} solves added in the first 50 ms, then ${perPass} a pass`;
          expect.soft(perPass, seen).toBeLessThanOrEqual(sketch.perPass);
          expect.soft(starting, seen).toBeLessThanOrEqual(sketch.starting);
        }
      }
    }, 60_000);
  }
});
