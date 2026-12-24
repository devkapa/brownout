/**
 * A board reads its pins against its own GND. Its inputs used to be taken as volts above the circuit's reference, while
 * the threshold and the ADC's range came from its own supply: right only for a board whose GND is that reference. One
 * whose GND sits elsewhere (on top of a battery, over a resistor in its ground wire, on a supply that nothing joins to
 * the battery's minus) read levels and voltages that were off by the difference.
 *
 * The programs are those of mcu-pin-sync.test.ts, on wiring that is lifted off the reference as a whole: what they
 * print must not change. pin_edges.hex, pin_loopback.hex and matrix_scan_no_delay.hex are the .ino files beside them.
 */
import { avrRunningEngine } from "../../helpers/avr-running-engine.js";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { ARDUINO_NANO_PINS, cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { setMcuFirmware, setRp2040Module, type MicrocontrollerCore } from "../../../src/sim/engine/mcu.js";
import { RP2040Mcu } from "../../../src/sim/engine/rp2040.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { anyStep, PinReadCheck, randomProgram } from "./pin-read-programs.js";

type Component = SimCircuit["components"][number];

const fixture = (name: string) => readFileSync(join(__dirname, `__fixtures__/${name}.hex`), "utf-8");

const part = (id: string, kind: string, pins: string, params: Record<string, number | string> = {}): Component =>
  ({ id, kind, pins: pins.split(" ").map((pin) => ({ id: pin })), params });
const resistor = (id: string, resistance: number): Component => part(id, "resistor", "a b", { resistance });
const battery = (id: string, voltage: number): Component =>
  part(id, "battery_pack", "pos neg", { voltage, rInternal: 0.01, capacityAh: 2, charge: 1 });
/** A board needs a program to have a core that is fed: this one blinks D13. */
const BLINK = fixture("blink");
const uno = (id: string, hex = BLINK): Component =>
  part(id, "arduino_uno", cloneArduinoUnoPins().map((pin) => pin.id).join(" "), { vcc: 5, usb_power: 1, hex });
const nano = (id: string, hex = BLINK): Component =>
  part(id, "arduino_nano", ARDUINO_NANO_PINS.map((pin) => pin.id).join(" "), { vcc: 5, usb_power: 1, hex });
const pico = (script = ""): Component =>
  part("board", "raspberry_pi_pico", [...new RP2040Mcu().ioPins, "3v3", "gnd"].join(" "), { vcc: 3.3, usb_power: 1, script: script.replaceAll("\n", "\r\n") });

/** Wires as "part.pin part.pin". */
const circuit = (components: Component[], ...wires: string[]): SimCircuit => ({
  components,
  wires: wires.map((wire) => {
    const [[fromComponent, fromPin], [toComponent, toPin]] = wire.split(" ").map((end) => end.split("."));
    return { from_component: fromComponent!, from_pin: fromPin!, to_component: toComponent!, to_pin: toPin! };
  }),
});

/** The circuit with this board's GND at `volts` above the circuit's reference, the minus of a battery beside it. */
function lifted(from: SimCircuit, volts: number, board = "board"): SimCircuit {
  if (volts === 0) return from;
  const { components, wires } = circuit(
    [battery("reference", 1), battery("lift", Math.abs(volts)), resistor("load", 10_000)],
    "reference.pos load.a", "load.b reference.neg",
    ...(volts > 0 ? ["reference.neg lift.neg", `lift.pos ${board}.gnd`] : ["reference.neg lift.pos", `lift.neg ${board}.gnd`]),
  );
  return { components: [...components, ...from.components], wires: [...wires, ...from.wires] };
}

const coreOf = (engine: SimEngine, id: string): MicrocontrollerCore & { _serialOut?: string } =>
  (engine as unknown as { state: { arduinos: Map<string, MicrocontrollerCore> } }).state.arduinos.get(id)!;

function load(loaded: SimCircuit): SimEngine {
  const engine = avrRunningEngine();
  engine.load(loaded);
  return engine;
}

function printed(loaded: SimCircuit, h: number, durationS: number): string {
  const engine = load(loaded);
  let serial = "";
  for (let i = 0; i < Math.round(durationS / h); i++) {
    engine.step(h);
    expect(engine.lastConverged).toBe(true);
    serial += engine.drainSerialOutput().board ?? "";
  }
  return serial;
}

/** The last level and voltage the engine fed each pin of a board over a few steps. */
function fed(loaded: SimCircuit, id = "board"): { levels: Map<string, 0 | 1>; volts: Map<string, number> } {
  const engine = load(loaded);
  const core = coreOf(engine, id);
  const [levels, volts] = [new Map<string, 0 | 1>(), new Map<string, number>()];
  const { setInputBit, setAnalogVolts } = core;
  core.setInputBit = function (pin, level) {
    levels.set(pin, level);
    setInputBit.call(this, pin, level);
  };
  core.setAnalogVolts = function (pin, v, vcc) {
    volts.set(pin, v);
    setAnalogVolts.call(this, pin, v, vcc);
  };
  for (let i = 0; i < 5; i++) engine.step(1e-4);
  expect(engine.lastConverged).toBe(true);
  return { levels, volts };
}

const LIFTS = [3, -3] as const;

beforeAll(() => {
  setMcuFirmware("raspberry_pi_pico", new Uint8Array(readFileSync(join(__dirname, "../../fixtures/firmware/pico-micropython.uf2"))));
  setRp2040Module(RP2040Mcu);
});

describe("a board whose GND is not the circuit's reference", () => {
  const dividers = (board: Component, supply: string, [low, high, analog]: [string, string, string]): SimCircuit => circuit(
    [board, resistor("down", 10_000), resistor("up", 10_000), resistor("top", 10_000), resistor("bottom", 10_000)],
    `down.a board.${low}`, "down.b board.gnd", `up.a board.${high}`, `up.b board.${supply}`,
    `top.a board.${supply}`, `top.b board.${analog}`, `bottom.a board.${analog}`, "bottom.b board.gnd",
  );

  it.each(LIFTS)("takes levels and voltages against its own GND, at %d V", (volts) => {
    for (const [board, supply, pins] of [
      [uno("board"), "5v", ["d2", "d3", "a0"]],
      [nano("board"), "5v", ["d2", "d3", "a7"]],
      [pico(), "3v3", ["gp2", "gp3", "gp26"]],
    ] as const) {
      const from = dividers(board, supply, [...pins]);
      const [expected, got] = [fed(from), fed(lifted(from, volts))];
      expect([board.kind, got.levels.get(pins[0]), got.levels.get(pins[1])]).toEqual([board.kind, 0, 1]);
      expect(expected.volts.get(pins[2])).toBeGreaterThan(1.5);
      expect(got.volts.get(pins[2])).toBeCloseTo(expected.volts.get(pins[2])!, 3);
    }
  });

  /** The wiring pin_loopback.ino describes. */
  const loopback = (board: Component): SimCircuit => circuit(
    [
      board, part("btn", "push_button", "a b", { closed: 0 }), resistor("ra", 10_000), resistor("rb", 10_000), resistor("rc", 10_000),
      part("cc", "capacitor", "a b", { capacitance: 2e-9 }), part("u1", "74ls04", "1a 1y 2a 2y 3a 3y gnd 4y 4a 5y 5a 6y 6a vcc"),
    ],
    "board.d7 btn.a", "btn.b board.gnd", "board.d2 board.d3", "board.d4 ra.a", "ra.b board.a0", "rb.a board.a0", "rb.b board.gnd",
    "board.d5 rc.a", "rc.b board.d6", "cc.a board.d6", "cc.b board.gnd", "board.5v u1.vcc", "board.gnd u1.gnd",
    "board.d8 u1.1a", "u1.1y u1.2a", "u1.2y board.d9", "u1.1y board.d10",
  );

  it.each(LIFTS)("reads a pull-up, a jumper, its ADC, a charging line and gates straight after a drive, at %d V", (volts) => {
    for (const board of [uno, nano]) {
      for (const h of [1e-3, 1e-4]) {
        const from = loopback(board("board", fixture("pin_loopback")));
        const [expected, got] = [from, lifted(from, volts)].map((each) => printed(each, h, 0.02).split("\r\n"));
        // How long the line took to charge is a count of clock ticks, and depends on the solver's steps.
        const [ticks, liftedTicks] = [expected!, got!].map((lines) => Number(lines.find((line) => line.startsWith("rc "))!.slice(3)));
        expect(Math.abs(liftedTicks! / ticks! - 1)).toBeLessThan(0.02);
        const rest = (lines: string[]) => lines.filter((line) => !line.startsWith("rc "));
        expect(rest(got!)).toEqual(rest(expected!));
        expect(rest(got!)).toContain("wire B2 5");
      }
    }
  });

  it.each(LIFTS)("reads what random programs do as the circuit gives it, whatever the step, at %d V", (volts) => {
    let reads = 0;
    for (const seed of [3, 5, 12, 14]) {
      const program = randomProgram(seed, 0.01);
      const check = new PinReadCheck({ ...program, circuit: lifted(program.circuit, volts, "uno1") }, program);
      for (const h of [1e-3, 1e-4, anyStep(seed)]) {
        const score = check.run(h);
        expect.soft([seed, score.wrong, score.falseEdges]).toEqual([seed, { rc: 0, gate: 0, counter: 0, contacts: 0 }, 0]);
        reads += Object.values(score.reads).reduce((sum, n) => sum + n, 0);
      }
    }
    expect(reads).toBeGreaterThan(100);
  }, 60_000);

  it.each(LIFTS)("counts a clock's edges on a Pico's PWM input, at %d V", (volts) => {
    const count = (lift: number): number => {
      const engine = load(lifted(circuit(
        [pico(), part("clock", "clock", "pos neg", { frequency: 2000 }), resistor("series", 1000)],
        "clock.neg board.gnd", "clock.pos series.a", "series.b board.gp3",
      ), lift));
      // As the pico-sdk sets slice 1 to count the rising edges of GP3, its B pin.
      const { rp2040 } = coreOf(engine, "board") as unknown as { rp2040: { writeUint32(address: number, value: number): void; readUint32(address: number): number } };
      rp2040.writeUint32(0x4001c004 + 4 * 3, 0b01010110);
      rp2040.writeUint32(0x40014004 + 8 * 3, 4);
      rp2040.writeUint32(0x40050014 + 0x10, 0xffff);
      rp2040.writeUint32(0x40050014 + 0x04, 1 << 4);
      rp2040.writeUint32(0x40050014, (2 << 4) | 1);
      for (let i = 0; i < 100; i++) engine.step(1e-4);
      return rp2040.readUint32(0x40050014 + 0x08);
    };
    const expected = count(0);
    expect(expected).toBeGreaterThan(15);
    expect(count(volts)).toBe(expected);
  }, 60_000);

  it("hears another board with its own GND a volt away, and is heard by it", () => {
    // Each drives one pin low and one high into the other, through 1 k, and each has a divider the other's ADC looks at.
    const boards = circuit(
      [
        battery("lift", 1), uno("low"), uno("high"),
        ...["l0", "l1", "h0", "h1"].map((id) => resistor(id, 1000)), ...["lt", "lb", "ht", "hb"].map((id) => resistor(id, 1000)),
      ],
      "low.gnd lift.neg", "high.gnd lift.pos",
      "low.gnd l0.a", "l0.b high.d2", "low.5v l1.a", "l1.b high.d3", "high.gnd h0.a", "h0.b low.d2", "high.5v h1.a", "h1.b low.d3",
      "low.5v lt.a", "lt.b high.a0", "high.a0 lb.a", "lb.b low.gnd", "high.5v ht.a", "ht.b low.a0", "low.a0 hb.a", "hb.b high.gnd",
    );
    const [low, high] = [fed(boards, "low"), fed(boards, "high")];
    expect([low.levels.get("d2"), low.levels.get("d3"), high.levels.get("d2"), high.levels.get("d3")]).toEqual([0, 1, 0, 1]);
    // The volt lifts one's 2.5 V to 3.5 V, and takes the other's down to 1.5 V.
    expect(low.volts.get("a0")).toBeCloseTo(3.5, 1);
    expect(high.volts.get("a0")).toBeCloseTo(1.5, 1);
  });

  it("reads over a resistor in its ground wire", () => {
    // 100 ohm carries the board's own 50 mA load back to the battery that is the reference, so its GND sits volts above it.
    const { levels, volts } = fed(circuit(
      [battery("reference", 5), uno("board"), resistor("wire", 100), resistor("load", 100), resistor("down", 10_000), resistor("top", 10_000), resistor("bottom", 10_000)],
      "board.gnd wire.a", "wire.b reference.neg", "board.5v load.a", "load.b reference.neg",
      "down.a board.d2", "down.b board.gnd", "top.a board.5v", "top.b board.a0", "bottom.a board.a0", "bottom.b board.gnd",
    ));
    expect(levels.get("d2")).toBe(0);
    expect(volts.get("a0")).toBeCloseTo(2.5, 1);
  });
});
