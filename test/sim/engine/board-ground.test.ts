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

// core-notyet aliases this file's SimEngine to the core adapter, which alone has the static `over`.
const ON_CORE = typeof (SimEngine as unknown as { over?: unknown }).over === "function";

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

  // UNJUDGED2 (b): what the board's own program reads, judged against the closed form: D2/GP2 pulled to GND reads 0,
  // D3/GP3 pulled to the supply reads 1, and the 10k/10k divider of the supply is half scale on the ADC
  // (ATmega328P, Atmel 7810D-AVR-01/15, 24.7: ADC = VIN * 1024 / VREF, so 512; RP2040 datasheet 4.9: 12 bits of
  // ADC_AVDD, 2048, which MicroPython's read_u16 gives as (raw << 4) | (raw >> 8) = 32776), within the datasheets'
  // 2 LSB absolute accuracy. gnd_levels.ino prints the Uno's and Nano's (ADC channel 0 is A0, 7 is A7). The Pico
  // shows its reads on GP10-GP12 (GP12 high when the ADC is within 2 LSB of half scale) and raises GP13 when done:
  // its serial has no public drain on classic.
  const GND_LEVELS = fixture("gnd_levels");
  const PICO_LEVELS = [
    "from machine import Pin, ADC",
    "a = ADC(26).read_u16()",
    "Pin(10, Pin.OUT, value=Pin(2, Pin.IN).value()); Pin(11, Pin.OUT, value=Pin(3, Pin.IN).value())",
    "Pin(12, Pin.OUT, value=1 if abs(a - 32776) <= 32 else 0); Pin(13, Pin.OUT, value=1)",
    "",
  ].join("\n");
  const printedLevels = (loaded: SimCircuit, id = "board"): string[] => printedBy(loaded, [id]).lines[0]!;
  /** What gnd_levels.ino prints on each of the boards `ids`, from one run, and a pin's volts above its board's GND after it. */
  const printedBy = (loaded: SimCircuit, ids: readonly string[]): { lines: string[][]; above: (id: string, pin: string) => number } => {
    const engine = load(loaded);
    const serial = ids.map(() => "");
    const line = /L (\d+ \d+ \d+ \d+)\r?\n/;
    for (let i = 0; i < 100 && !serial.every((each) => line.test(each)); i++) {
      engine.step(1e-3);
      const out = engine.drainSerialOutput();
      ids.forEach((id, k) => (serial[k] += out[id] ?? ""));
    }
    const v = (id: string, pin: string) => engine.getNetV()[engine.getNetIdForPin(id, pin)!] ?? 0;
    return { lines: serial.map((each) => line.exec(each)?.[1]?.split(" ") ?? []), above: (id, pin) => v(id, pin) - v(id, "gnd") };
  };
  /**
   * The ADC count the board's program read for `volts` above its own GND, to the datasheet's 2 LSB (ATmega328P 24.7:
   * VIN * 1024 / VREF). VREF is the model's AVCC: on the core the board's own 5V rail above its GND (AVCC1, release
   * blocker 61; it sags a few tens of mV under these loads), on classic avr8js's constant 5.0 V.
   */
  const adcNear = (got: string | undefined, volts: number, what: string, avcc: number) => {
    const vref = ON_CORE ? avcc : 5;
    expect(Math.abs(Number(got) - (volts * 1024) / vref), `${what}: ADC ${got} for ${volts} V on ${vref} V`).toBeLessThanOrEqual(2);
  };
  /** GP10-GP12 as 0/1 against the Pico's own GND, once GP13 is up (each pin loaded by 100k to that GND). */
  const shownLevels = (loaded: SimCircuit): number[] => {
    const shown = ["gp10", "gp11", "gp12", "gp13"];
    const engine = load({
      components: [...loaded.components, ...shown.map((pin) => resistor(`show_${pin}`, 100_000))],
      wires: [...loaded.wires, ...shown.flatMap((pin) => circuit([], `board.${pin} show_${pin}.a`, `show_${pin}.b board.gnd`).wires)],
    });
    const net = (pin: string) => engine.getNetIdForPin("board", pin)!;
    const level = (pin: string) => ((engine.getNetV()[net(pin)] ?? 0) - (engine.getNetV()[net("gnd")] ?? 0) > 1.65 ? 1 : 0);
    for (let i = 0; i < 2000 && level("gp13") === 0; i++) engine.step(1e-3);
    return shown.map(level);
  };
  it.each(LIFTS)("takes levels and voltages against its own GND, at %d V", (volts) => {
    for (const [board, analog] of [[uno("board", GND_LEVELS), 2], [nano("board", GND_LEVELS), 3]] as const) {
      const adcs: number[] = [];
      for (const lift of [0, volts]) {
        const got = printedLevels(lifted(dividers(board, "5v", ["d2", "d3", analog === 2 ? "a0" : "a7"]), lift));
        expect([board.kind, lift, got[0], got[1]]).toEqual([board.kind, lift, "0", "1"]);
        adcs.push(Number(got[analog]));
        // The Nano's 5V is its USB through the Schottky D1 (about 4.76 V here), and its AVCC is that same rail, so the
        // divider is still half scale. Classic reads it against a nominal 5 V (487, 25 LSB low; UNJUDGED2 NOTES), so the
        // Nano is held to the lift changing nothing, the Uno to the closed form as well.
        if (board.kind === "arduino_uno") expect(Math.abs(adcs.at(-1)! - 512), `Uno at ${lift} V: ADC ${adcs.at(-1)}`).toBeLessThanOrEqual(2);
      }
      expect(Math.abs(adcs[1]! - adcs[0]!), `${board.kind}: ADC ${adcs[0]} unlifted, ${adcs[1]} at ${volts} V`).toBeLessThanOrEqual(1);
    }
    for (const lift of [0, volts]) {
      expect([lift, ...shownLevels(lifted(dividers(pico(PICO_LEVELS), "3v3", ["gp2", "gp3", "gp26"]), lift))]).toEqual([lift, 0, 1, 1, 1]);
    }
  }, 60_000);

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
    // Each feeds one pin its GND and one its 5V into the other, through 1 k, and each has a divider the other's ADC
    // looks at. What the boards' own programs read (gnd_levels.ino), judged against the closed form: the volt lifts one's
    // 2.5 V to 3.5 V above its GND (ADC 716.8), takes the other's down to 1.5 V (307.2); the GND fed 1 V under or over
    // reads 0, the 5V fed 4 V or 6 V above reads 1 (the threshold is 0.6 * 5 V).
    const boards = circuit(
      [
        battery("lift", 1), uno("low", GND_LEVELS), uno("high", GND_LEVELS),
        ...["l0", "l1", "h0", "h1"].map((id) => resistor(id, 1000)), ...["lt", "lb", "ht", "hb"].map((id) => resistor(id, 1000)),
      ],
      "low.gnd lift.neg", "high.gnd lift.pos",
      "low.gnd l0.a", "l0.b high.d2", "low.5v l1.a", "l1.b high.d3", "high.gnd h0.a", "h0.b low.d2", "high.5v h1.a", "h1.b low.d3",
      "low.5v lt.a", "lt.b high.a0", "high.a0 lb.a", "lb.b low.gnd", "high.5v ht.a", "ht.b low.a0", "low.a0 hb.a", "hb.b high.gnd",
    );
    const { lines: [low, high], above } = printedBy(boards, ["low", "high"]);
    expect([low![0], low![1], high![0], high![1]]).toEqual(["0", "1", "0", "1"]);
    // The volts on each A0 above its own GND (the bound the fed volts were held to), and what its program read of them.
    expect(above("low", "a0")).toBeCloseTo(3.5, 1);
    expect(above("high", "a0")).toBeCloseTo(1.5, 1);
    adcNear(low![2], above("low", "a0"), "low", above("low", "5v"));
    adcNear(high![2], above("high", "a0"), "high", above("high", "5v"));
  });

  it("reads over a resistor in its ground wire", () => {
    // 100 ohm carries the board's own load back to the battery's minus, so its GND sits volts away from the reference:
    // D2 pulled to that GND reads 0 and the 10k/10k divider of its 5V is half scale, wherever the GND sits.
    const { lines: [got], above } = printedBy(circuit(
      [battery("reference", 5), uno("board", GND_LEVELS), resistor("wire", 100), resistor("load", 100), resistor("down", 10_000), resistor("top", 10_000), resistor("bottom", 10_000)],
      "board.gnd wire.a", "wire.b reference.neg", "board.5v load.a", "load.b reference.neg",
      "down.a board.d2", "down.b board.gnd", "top.a board.5v", "top.b board.a0", "bottom.a board.a0", "bottom.b board.gnd",
    ), ["board"]);
    expect(got![0]).toBe("0");
    expect(above("board", "a0")).toBeCloseTo(2.5, 1);
    // The divider's closed form, half the rail above the GND, to W0 (100 uV + 1e-3 |v|).
    const half = above("board", "5v") / 2;
    expect(Math.abs(above("board", "a0") - half)).toBeLessThanOrEqual(1e-4 + 1e-3 * Math.abs(half));
    adcNear(got![2], above("board", "a0"), "board", above("board", "5v"));
  });
});
