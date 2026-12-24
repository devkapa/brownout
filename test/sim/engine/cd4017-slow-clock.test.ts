/**
 * A CD4017 counts each clock pulse once, however slow the clock's edges are.
 *
 * TI's CD4017B data sheet (SCHS027): "Schmitt trigger action in the CLOCK
 * input circuit provides pulse shaping that allows unlimited clock input
 * pulse rise and fall times." The engine read CLOCK as a plain input, and a
 * plain input between VIL and VIH takes a seeded level that is drawn again
 * every 10 ms, so an edge that spent tens of milliseconds there could read
 * high, low and high again and count two or three times.
 *
 * The data sheet gives no trigger thresholds. The catalog uses the typical
 * ones of TI's CD40106B Schmitt inverter (SCHS097F), the same CMOS-4000B
 * family: 2.9 V and 1.9 V at 5 V, 5.9 V and 3.9 V at 10 V, 8.8 V and 5.8 V
 * at 15 V. The engine scales the 5 V pair with the supply.
 */
import { describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";

type Component = SimCircuit["components"][number];

const CD4017_PINS = ["q5", "q1", "q0", "q2", "q6", "q7", "q3", "gnd", "q8", "q4", "q9", "co", "clkinh", "clk", "reset", "vcc"];

function part(id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component {
  return { id, kind: kind as Component["kind"], pins: pins.map((pin) => ({ id: pin })), params };
}

function wire(from: string, fromPin: string, to: string, toPin: string): SimCircuit["wires"][number] {
  return { from_component: from, from_pin: fromPin, to_component: to, to_pin: toPin };
}

/** A CD4017 on `vcc` volts, counting: RESET and CLKINH low. */
function counterOn(vcc: number, clock: { components: Component[]; wires: SimCircuit["wires"] }): SimCircuit {
  return {
    components: [part("v", "voltage_source", ["pos", "neg"], { voltage: vcc }), part("u1", "cd4017", CD4017_PINS), ...clock.components],
    wires: [
      wire("v", "pos", "u1", "vcc"),
      wire("v", "neg", "u1", "gnd"),
      wire("v", "neg", "u1", "reset"),
      wire("v", "neg", "u1", "clkinh"),
      ...clock.wires,
    ],
  };
}

/** A 0 V to `vcc` pulse source through 1 kohm into `farads` on CLK. */
function pulsesThroughRc(vcc: number, farads: number, pw: number, per: number): SimCircuit {
  return counterOn(vcc, {
    components: [
      part("clk", "pulse_gen", ["pos", "neg"], { v1: 0, v2: vcc, td: 0.001, tr: 1e-6, tf: 1e-6, pw, per }),
      part("r", "resistor", ["a", "b"], { resistance: 1000 }),
      part("c", "capacitor", ["a", "b"], { capacitance: farads }),
    ],
    wires: [
      wire("clk", "pos", "r", "a"),
      wire("clk", "neg", "v", "neg"),
      wire("r", "b", "u1", "clk"),
      wire("c", "a", "u1", "clk"),
      wire("c", "b", "v", "neg"),
    ],
  });
}

const countOf = (engine: SimEngine): number => engine.digitalState["u1"] ?? 0;

/** Step `engine` for `seconds` and total the CD4017's advances from `last`, across its wrap at ten. */
function advances(engine: SimEngine, h: number, seconds: number, last = countOf(engine)): number {
  let total = 0;
  const steps = Math.round(seconds / h);
  for (let i = 0; i < steps; i++) {
    engine.step(h);
    const count = countOf(engine);
    total += (count - last + 10) % 10;
    last = count;
  }
  return total;
}

function countPulses(circuit: SimCircuit, h: number, seconds: number): number {
  const engine = new SimEngine();
  engine.load(circuit);
  return advances(engine, h, seconds);
}

describe("CD4017 - a slow clock edge counts once", () => {
  const PULSES = 20;
  for (const uF of [1, 3.3, 10, 25]) {
    for (const h of [1e-3, 1e-4]) {
      it(`counts ${PULSES} pulses through 1 kohm into ${uF} uF, ${h * 1e6} us steps`, () => {
        // Over six time constants a half period, so every pulse crosses both
        // thresholds; not a whole number of 10 ms, so the edges drift through it.
        const pw = 6.37 * 1000 * uF * 1e-6;
        const circuit = pulsesThroughRc(5, uF * 1e-6, pw, 2 * pw);
        expect(countPulses(circuit, h, 2 * pw * PULSES + 0.001)).toBe(PULSES);
      });
    }
  }

  for (const vcc of [3.3, 10, 15]) {
    it(`counts ${PULSES} pulses through 1 kohm into 10 uF on a ${vcc} V supply`, () => {
      const circuit = pulsesThroughRc(vcc, 10e-6, 0.0637, 0.1274);
      expect(countPulses(circuit, 1e-3, 0.1274 * PULSES + 0.001)).toBe(PULSES);
    });
  }

  it("counts ramps that take a second to rise and a second to fall", () => {
    const circuit = counterOn(5, {
      components: [part("clk", "pulse_gen", ["pos", "neg"], { v1: 0, v2: 5, td: 0, tr: 1, tf: 1, pw: 0.1, per: 2.2 })],
      wires: [wire("clk", "pos", "u1", "clk"), wire("clk", "neg", "v", "neg")],
    });
    expect(countPulses(circuit, 1e-3, 2.2 * 5)).toBe(5);
  });
});

describe("CD4017 - CLK trigger thresholds", () => {
  // CD40106B (SCHS097F), typical at 25 C. The scaled 5 V pair is within 0.1 V
  // of the sheet's own 10 V and 15 V figures.
  for (const { vcc, plus, minus } of [
    { vcc: 5, plus: 2.9, minus: 1.9 },
    { vcc: 10, plus: 5.9, minus: 3.9 },
    { vcc: 15, plus: 8.8, minus: 5.8 },
  ]) {
    it(`at ${vcc} V rises at ${plus} V and re-arms at ${minus} V`, () => {
      const circuit = counterOn(vcc, {
        components: [part("clk", "voltage_source", ["pos", "neg"], { voltage: 0 })],
        wires: [wire("clk", "pos", "u1", "clk"), wire("clk", "neg", "v", "neg")],
      });
      const engine = new SimEngine();
      const drive = (volts: number): number => {
        circuit.components.find((c) => c.id === "clk")!.params.voltage = volts;
        // A reload solves once, so the count is read before it.
        const before = countOf(engine);
        engine.load(circuit);
        // 50 ms: five redraws of a plain input's undefined level.
        return advances(engine, 1e-3, 0.05, before);
      };
      const near = 0.15;
      expect(drive(0)).toBe(0);
      expect(drive(plus - near), "just under VT+").toBe(0);
      expect(drive(plus + near), "just over VT+").toBe(1);
      expect(drive(minus + near), "just over VT-").toBe(0);
      expect(drive(plus + near), "back up without passing VT-").toBe(0);
      expect(drive(minus - near), "just under VT-").toBe(0);
      expect(drive(plus + near), "a second rise").toBe(1);
    });
  }
});

describe("CD4017 - CLK driven by a microcontroller", () => {
  /** Intel HEX for a list of 16-bit AVR words, from address 0. */
  const intelHex = (words: number[]): string => {
    const bytes = words.flatMap((word) => [word & 0xff, word >> 8]);
    const lines: string[] = [];
    for (let at = 0; at < bytes.length; at += 16) {
      const data = bytes.slice(at, at + 16);
      const record = [data.length, at >> 8, at & 0xff, 0, ...data];
      const checksum = -record.reduce((sum, b) => sum + b, 0) & 0xff;
      lines.push(":" + [...record, checksum].map((b) => b.toString(16).padStart(2, "0")).join("").toUpperCase());
    }
    return [...lines, ":00000001FF", ""].join("\n");
  };
  const sbi = (io: number, bit: number) => 0x9a00 | (io << 3) | bit;
  const cbi = (io: number, bit: number) => 0x9800 | (io << 3) | bit;
  const DDRB = 0x04;
  const PORTB = 0x05;
  const D12 = 4;
  /** Busy-wait about 5 ms: ldi r24,0xff; ldi r25,0x4d; sbiw r24,1; brne -2. */
  const WAIT_5MS = [0xef8f, 0xe49d, 0x9701, 0xf7f1];
  const HALT = 0xcfff;

  /** An Uno with D12 on CLK, and a divider that holds CLK at 2.4 V when D12 is an input. */
  function unoBoard(words: number[]): SimCircuit {
    return {
      components: [
        part("uno", "arduino_uno", cloneArduinoUnoPins().map((pin) => pin.id), { vcc: 5, hex: intelHex(words), usb_power: 1 }),
        part("u1", "cd4017", CD4017_PINS),
        part("ra", "resistor", ["a", "b"], { resistance: 13000 }),
        part("rb", "resistor", ["a", "b"], { resistance: 12000 }),
      ],
      wires: [
        wire("uno", "5v", "u1", "vcc"),
        wire("uno", "gnd", "u1", "gnd"),
        wire("uno", "gnd", "u1", "reset"),
        wire("uno", "gnd", "u1", "clkinh"),
        wire("uno", "d12", "u1", "clk"),
        wire("uno", "5v", "ra", "a"),
        wire("ra", "b", "u1", "clk"),
        wire("rb", "a", "u1", "clk"),
        wire("rb", "b", "uno", "gnd"),
      ],
    };
  }

  function countsOf(words: number[]): number {
    const engine = new SimEngine();
    engine.load(unoBoard(words));
    return advances(engine, 1e-4, 0.12);
  }

  // D12 let go (an input, no pull-up), and driven high.
  const release = [cbi(DDRB, D12), cbi(PORTB, D12)];
  const driveHigh = [sbi(PORTB, D12), sbi(DDRB, D12)];
  const lowFirst = [cbi(PORTB, D12), sbi(DDRB, D12), ...WAIT_5MS];

  it("counts one rise when D12 lets go inside the band and drives high again", () => {
    const again = [...release, ...WAIT_5MS, ...driveHigh];
    const words = [...lowFirst, sbi(PORTB, D12), ...Array.from({ length: 16 }, () => again).flat(), HALT];
    expect(countsOf(words)).toBe(1);
  });

  it("counts every pulse of a few microseconds", () => {
    const pulse = [sbi(PORTB, D12), cbi(PORTB, D12)];
    expect(countsOf([...lowFirst, ...pulse, ...pulse, ...pulse, ...pulse, ...pulse, ...pulse, HALT])).toBe(6);
  });
});
