/**
 * A program that drives a pin and reads another (or the same one) straight away reads the circuit as the drive left
 * it, not as the last engine step solved it.
 *
 * The board samples its inputs once per engine step, so without this a scan of a button matrix with no wait in it
 * read every row as it stood before its column went low, and named the wrong button.
 *
 * matrix_scan_no_delay.hex, pin_loopback.hex, shiftin_165_after_clock.hex and toggle_and_read.hex are the .ino files
 * beside them, built with avr-gcc 7.3.0 against the Arduino AVR core 1.8.6 for the Uno.
 */
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { HeadlessRunner } from "../../../src/host/headless.js";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { setMcuFirmware, setRp2040Module } from "../../../src/sim/engine/mcu.js";
import { SOLVES_PER_100US } from "../../../src/sim/engine/pin-sync.js";
import { RP2040Mcu } from "../../../src/sim/engine/rp2040.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];

const fixture = (name: string) => readFileSync(join(__dirname, `__fixtures__/${name}.hex`), "utf-8");
const MATRIX = fixture("matrix_scan_no_delay");
const LOOPBACK = fixture("pin_loopback");
const AFTER_CLOCK = fixture("shiftin_165_after_clock");
const TOGGLE = fixture("toggle_and_read");
const BLINK = fixture("blink");

const LS04_PINS = "1a,1y,2a,2y,3a,3y,gnd,4y,4a,5y,5a,6y,6a,vcc".split(",");

function wire(from: string, fromPin: string, to: string, toPin: string): SimCircuit["wires"][number] {
  return { from_component: from, from_pin: fromPin, to_component: to, to_pin: toPin };
}

function part(id: string, kind: string, pins: string[], params: Record<string, number> = {}): Component {
  return { id, kind, pins: pins.map((pin) => ({ id: pin })), params };
}

function uno(hex: string, id = "uno"): Component {
  return { id, kind: "arduino_uno", pins: cloneArduinoUnoPins().map((pin) => ({ id: pin.id })), params: { vcc: 5, hex, usb_power: 1 } };
}

/** Nine buttons, "1" to "9" by rows: rows on D8-D10, columns on D2-D4. */
function matrix(held: string, hex = MATRIX): SimCircuit {
  const components = [uno(hex)];
  const wires: SimCircuit["wires"] = [];
  for (let i = 0; i < 9; i++) {
    const id = `b${i + 1}`;
    components.push(part(id, "push_button", ["a", "b"], { closed: held.includes(String(i + 1)) ? 1 : 0 }));
    wires.push(wire("uno", `d${8 + Math.floor(i / 3)}`, id, "a"), wire("uno", `d${2 + (i % 3)}`, id, "b"));
  }
  return { components, wires };
}

function run(circuit: SimCircuit, h: number, durationS: number): { engine: SimEngine; serial: string } {
  const engine = new SimEngine();
  engine.load(circuit);
  let serial = "";
  for (let i = 0; i < Math.round(durationS / h); i++) {
    engine.step(h);
    serial += engine.drainSerialOutput().uno ?? "";
  }
  return { engine, serial };
}

const lastScan = (serial: string) => [...serial.matchAll(/\[(.*)\]/g)].at(-1)?.[1];

describe("a push-button matrix scanned with no wait", () => {
  for (const h of [1e-3, 1e-4, 1.7e-5]) {
    it(`names each button, stepping ${h * 1e6} us`, () => {
      for (const button of "123456789") expect(lastScan(run(matrix(button), h, 0.01).serial)).toBe(button);
    });

    it(`names none, several, and the ghost of three corners, stepping ${h * 1e6} us`, () => {
      expect(lastScan(run(matrix(""), h, 0.01).serial)).toBe("");
      expect(lastScan(run(matrix("159"), h, 0.01).serial)).toBe("159");
      // 1, 2 and 4 held join both rows to both columns: 5 reads held too, as on a matrix with no diodes.
      expect(lastScan(run(matrix("124"), h, 0.01).serial)).toBe("1245");
    });
  }

  it("names the button in a host run", () => {
    const runner = new HeadlessRunner();
    runner.load(matrix("6"));
    let serial = "";
    runner.run({
      durationS: 0.01,
      onSample: () => {
        serial += runner.engine.drainSerialOutput().uno ?? "";
      },
    });
    expect(lastScan(serial)).toBe("6");
  });
});

/** The wiring pin_loopback.ino describes: `ohms` and `farads` are the RC between D5 and D6. */
function loopback(ohms = 10_000, farads = 2e-9): SimCircuit {
  return {
    components: [
      uno(LOOPBACK),
      part("btn", "push_button", ["a", "b"], { closed: 0 }),
      part("ra", "resistor", ["a", "b"], { resistance: 10_000 }),
      part("rb", "resistor", ["a", "b"], { resistance: 10_000 }),
      part("rc", "resistor", ["a", "b"], { resistance: ohms }),
      part("cc", "capacitor", ["a", "b"], { capacitance: farads }),
      part("u1", "74ls04", LS04_PINS),
    ],
    wires: [
      wire("uno", "d7", "btn", "a"), wire("btn", "b", "uno", "gnd"),
      wire("uno", "d2", "uno", "d3"),
      wire("uno", "d4", "ra", "a"), wire("ra", "b", "uno", "a0"), wire("rb", "a", "uno", "a0"), wire("rb", "b", "uno", "gnd"),
      wire("uno", "d5", "rc", "a"), wire("rc", "b", "uno", "d6"), wire("cc", "a", "uno", "d6"), wire("cc", "b", "uno", "gnd"),
      wire("uno", "5v", "u1", "vcc"), wire("uno", "gnd", "u1", "gnd"),
      wire("uno", "d8", "u1", "1a"), wire("u1", "1y", "u1", "2a"), wire("u1", "2y", "uno", "d9"), wire("u1", "1y", "uno", "d10"),
    ],
  };
}

const lineOf = (serial: string, name: string) => new RegExp(`^${name} (.*)\\r$`, "m").exec(serial)?.[1];

describe("a pin read straight after a drive", () => {
  for (const h of [1e-3, 1e-4, 1.7e-5]) {
    describe(`stepping ${h * 1e6} us`, () => {
      const { serial } = run(loopback(), h, 0.02);

      it("reads a pull-up it has just turned on", () => {
        expect(lineOf(serial, "pull")).toBe("1");
      });

      it("reads what a jumper carries, by digitalWrite and one instruction after a port write", () => {
        expect(lineOf(serial, "wire")).toBe("B2 5");
      });

      it("reads a divider's voltage with analogRead", () => {
        const [high, low] = lineOf(serial, "adc")!.split(" ").map(Number);
        expect(high).toBeGreaterThan(505);
        expect(high).toBeLessThan(515);
        expect(low).toBe(0);
      });

      it("reads through logic gates", () => {
        expect(lineOf(serial, "gate")).toBe("B2 4D");
        expect(serial).toContain("done");
      });
    });
  }

  it("reads an RC line high when it has charged, not at once and not a step later", () => {
    // 10k and 2 nF: 20 us. The input reads high at 0.6 VCC, 0.916 time constants after the drive: 18.3 us, 293 ticks.
    const { serial } = run(loopback(), 1e-3, 0.02);
    const ticks = Number(lineOf(serial, "rc"));
    expect(ticks).toBeGreaterThan(293 * 0.85);
    expect(ticks).toBeLessThan(293 * 1.15);
  });
});

describe("a 74HC165 read straight after its clock", () => {
  it("gives the bit that clock shifted out", () => {
    const pins = "/pl,cp,d4,d5,d6,d7,/q7,gnd,ds,d0,d1,d2,d3,q7,cp_inh,vcc".split(",");
    // D7 to D0 hold 0xB2; the first bit is out before any clock, so the seven after it are 0x32.
    const levels = [...(0xb2).toString(2)].map((bit, i) => wire("uno", bit === "1" ? "5v" : "gnd", "u1", `d${7 - i}`));
    const circuit: SimCircuit = {
      components: [uno(AFTER_CLOCK), part("u1", "74hc165", pins)],
      wires: [
        ...levels,
        wire("uno", "5v", "u1", "vcc"), wire("uno", "gnd", "u1", "gnd"), wire("uno", "gnd", "u1", "cp_inh"), wire("uno", "gnd", "u1", "ds"),
        wire("uno", "d8", "u1", "/pl"), wire("uno", "d9", "u1", "cp"), wire("u1", "q7", "uno", "d10"),
      ],
    };
    for (const h of [1e-3, 1e-4, 1.7e-5]) expect(run(circuit, h, 0.01).serial.trim()).toBe("32");
  });
});

describe("a Pico's pin read straight after a drive", () => {
  it("reads a jumper, a button matrix and an ADC divider from MicroPython", () => {
    setMcuFirmware("raspberry_pi_pico", new Uint8Array(readFileSync(join(__dirname, "../../fixtures/firmware/pico-micropython.uf2"))));
    setRp2040Module(RP2040Mcu);
    const script = `
from machine import Pin, ADC
o = Pin(2, Pin.OUT); i = Pin(3, Pin.IN)
v = 0
for b in range(8):
    o.value((0xB2 >> b) & 1)
    v |= i.value() << b
rows = [Pin(6, Pin.IN, Pin.PULL_UP), Pin(7, Pin.IN, Pin.PULL_UP)]
held = ''
for c in (0, 1):
    col = Pin(4 + c, Pin.OUT, value=0)
    for r in (0, 1):
        if not rows[r].value():
            held += str(r * 2 + c)
    col.init(Pin.IN, None)
a = ADC(26)
d = Pin(8, Pin.OUT, value=1)
high = a.read_u16()
d.value(0)
low = a.read_u16()
print('GOT %02X [%s] %d %d.' % (v, held, high, low))
`.replaceAll("\n", "\r\n");
    const button = (id: string, closed: number) => part(id, "push_button", ["a", "b"], { closed });
    const circuit: SimCircuit = {
      components: [
        { id: "pico", kind: "raspberry_pi_pico", pins: [...new RP2040Mcu().ioPins, "3v3", "gnd"].map((id) => ({ id })), params: { vcc: 3.3, script } },
        button("b0", 0), button("b1", 0), button("b2", 1), button("b3", 0),
        part("ra", "resistor", ["a", "b"], { resistance: 10_000 }), part("rb", "resistor", ["a", "b"], { resistance: 10_000 }),
      ],
      wires: [
        wire("pico", "gp2", "pico", "gp3"),
        ...[0, 1, 2, 3].flatMap((k) => [wire("pico", `gp${4 + (k % 2)}`, `b${k}`, "a"), wire("pico", `gp${6 + (k >> 1)}`, `b${k}`, "b")]),
        wire("pico", "gp8", "ra", "a"), wire("ra", "b", "pico", "gp26"), wire("rb", "a", "pico", "gp26"), wire("rb", "b", "pico", "gnd"),
      ],
    };
    const engine = new SimEngine();
    engine.load(circuit);
    const serial = () => (engine as unknown as { state: { arduinos: Map<string, { _serialOut: string }> } }).state.arduinos.get("pico")!._serialOut;
    const got = /GOT (\w+) (\[\d*\]) (\d+) (\d+)\./;
    for (let i = 0; i < 1000 && !got.test(serial()); i++) engine.step(1e-3);
    const [, wireByte, held, high, low] = got.exec(serial())!;
    expect(wireByte).toBe("B2");
    expect(held).toBe("[2]");
    expect(Number(high)).toBeGreaterThan(32_000);
    expect(Number(high)).toBeLessThan(33_000);
    expect(Number(low)).toBeLessThan(100);
  }, 60_000);
});

describe("what the synchronising solves leave alone", () => {
  /** D5 toggles into 1k and 100 nF, read on D6; `synced` off runs the board as it ran before. */
  function toggling(synced: boolean): SimEngine {
    const engine = new SimEngine();
    engine.load({
      components: [uno(TOGGLE), part("r", "resistor", ["a", "b"], { resistance: 1000 }), part("c", "capacitor", ["a", "b"], { capacitance: 1e-7 })],
      wires: [wire("uno", "d5", "r", "a"), wire("r", "b", "uno", "d6"), wire("c", "a", "uno", "d6"), wire("c", "b", "uno", "gnd")],
    });
    const mcu = (engine as unknown as { state: { arduinos: Map<string, { setStepPinSync?: unknown }> } }).state.arduinos.get("uno")!;
    if (!synced) mcu.setStepPinSync = undefined;
    return engine;
  }

  it("leaves the committed circuit as the step solved it", () => {
    const [ahead, plain] = [toggling(true), toggling(false)];
    for (let i = 0; i < 50; i++) {
      ahead.step(1e-4);
      plain.step(1e-4);
      expect(ahead.simTime).toBe(plain.simTime);
      for (const [net, volts] of Object.entries(plain.getNetV())) expect(ahead.getNetV()[net]).toBeCloseTo(volts, 9);
      for (const [id, amps] of Object.entries(plain.getElementI())) expect(ahead.getElementI()[id]).toBeCloseTo(amps, 9);
    }
    expect(ahead.electricalSolveCount).toBeGreaterThan(plain.electricalSolveCount);
  });

  it("caps the solves of a loop that toggles a pin and reads one behind a capacitor", () => {
    const engine = toggling(true);
    for (let i = 0; i < 10; i++) {
      const before = engine.electricalSolveCount;
      engine.step(1e-4);
      expect(engine.electricalSolveCount - before).toBeLessThanOrEqual(1 + 2 * SOLVES_PER_100US);
    }
  });

  it("adds no solve to a program that reads nothing it drives", () => {
    const engine = new SimEngine();
    engine.load(matrix("5", BLINK));
    const before = engine.electricalSolveCount;
    for (let i = 0; i < 100; i++) engine.step(1e-4);
    expect(engine.electricalSolveCount - before).toBe(100);
  });

  it("bounds the solves a scan with no wait adds to a step", () => {
    const engine = new SimEngine();
    engine.load(matrix("5"));
    let worst = 0;
    for (let i = 0; i < 100; i++) {
      const before = engine.electricalSolveCount;
      engine.step(1e-3);
      worst = Math.max(worst, engine.electricalSolveCount - before);
    }
    // Three columns low one at a time, and none: a matrix of contacts has one answer for each, however often it is scanned.
    expect(worst).toBeLessThanOrEqual(1 + 6);
  });
});
