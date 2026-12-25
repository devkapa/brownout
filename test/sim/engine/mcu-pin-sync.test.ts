/**
 * A program that drives a pin and reads another (or the same one) straight away reads the circuit as the drive left
 * it, not as the last engine step solved it.
 *
 * The board samples its inputs once per engine step, so without this a scan of a button matrix with no wait in it
 * read every row as it stood before its column went low, and named the wrong button.
 *
 * echo_width.hex, matrix_scan_no_delay.hex, pin_counter_aside.hex, pin_edges.hex, pin_groups.hex, pin_loopback.hex, pin_timing.hex,
 * shiftin_165_after_clock.hex, toggle_and_read.hex and toggle_bursts.hex are the .ino files beside them, built with
 * avr-gcc 7.3.0 against the Arduino AVR core 1.8.6 for the Uno.
 */
import { AVR_START_UP_S } from "../../../src/sim/engine/arduino.js";
import { avrRunningEngine, avrRunningRunner } from "../../helpers/avr-running-engine.js";
import { beforeAll, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import { type MicrocontrollerCore, setMcuFirmware, setRp2040Module } from "../../../src/sim/engine/mcu.js";
import { SOLVES_PER_100US } from "../../../src/sim/engine/pin-sync.js";
import { RP2040Mcu } from "../../../src/sim/engine/rp2040.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { ScriptedMcu } from "./pin-read-programs.js";

type Component = SimCircuit["components"][number];

const fixture = (name: string) => readFileSync(join(__dirname, `__fixtures__/${name}.hex`), "utf-8");
const MATRIX = fixture("matrix_scan_no_delay");
const LOOPBACK = fixture("pin_loopback");
const AFTER_CLOCK = fixture("shiftin_165_after_clock");
const TOGGLE = fixture("toggle_and_read");
const EDGES = fixture("pin_edges");
const BURSTS = fixture("toggle_bursts");
const TIMING = fixture("pin_timing");
const ECHO = fixture("echo_width");
const GROUPS = fixture("pin_groups");
const ASIDE = fixture("pin_counter_aside");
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
  const engine = avrRunningEngine();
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
    const runner = avrRunningRunner();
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
      // Run at the first case, not while the file is collected: a core that declines the circuit throws in a case.
      let ran: { serial: string } | undefined;
      const result = () => (ran ??= run(loopback(), h, 0.02));

      it("reads a pull-up it has just turned on", () => {
        expect(lineOf(result().serial, "pull")).toBe("1");
      });

      it("reads what a jumper carries, by digitalWrite and one instruction after a port write", () => {
        expect(lineOf(result().serial, "wire")).toBe("B2 5");
      });

      it("reads a divider's voltage with analogRead", () => {
        const [high, low] = lineOf(result().serial, "adc")!.split(" ").map(Number);
        expect(high).toBeGreaterThan(505);
        expect(high).toBeLessThan(515);
        expect(low).toBe(0);
      });

      it("reads through logic gates", () => {
        expect(lineOf(result().serial, "gate")).toBe("B2 4D");
        expect(result().serial).toContain("done");
      });
    });
  }

  /** A jumper from D2 to D3 whose net also touches `pins` of a second Uno. */
  function shared(second: Component, ...pins: string[]): SimCircuit {
    const circuit = loopback();
    circuit.components.push(second);
    circuit.wires.push(wire("uno", "gnd", "uno2", "gnd"), ...pins.map((pin) => wire("uno", "d3", "uno2", pin)));
    return circuit;
  }

  it("reads a jumper that also goes to another board: one with no sketch, one's RESET, and one with no power", () => {
    const off = uno("", "uno2");
    off.params!.usb_power = 0;
    for (const circuit of [shared(uno("", "uno2"), "d7"), shared(uno(BLINK, "uno2"), "reset"), shared(off, "5v")]) {
      expect(lineOf(run(circuit, 1e-4, 0.02).serial, "wire")).toBe("B2 5");
    }
  });
});

describe("a line read straight after a drive, over many steps", () => {
  /** What pin_edges.ino describes, with `gates` inverters from D8 to D2. */
  function edges(gates: number): SimCircuit {
    const chain = Array.from({ length: gates }, (_, i) => [`${i + 1}a`, `${i + 1}y`] as const);
    return {
      components: [
        uno(EDGES),
        part("rc", "resistor", ["a", "b"], { resistance: 10_000 }),
        part("cc", "capacitor", ["a", "b"], { capacitance: 2e-9 }),
        part("load", "resistor", ["a", "b"], { resistance: 100_000 }),
        part("u1", "74ls04", LS04_PINS),
      ],
      wires: [
        wire("uno", "d5", "rc", "a"), wire("rc", "b", "uno", "d6"), wire("cc", "a", "uno", "d6"), wire("cc", "b", "uno", "gnd"),
        wire("uno", "a0", "load", "a"), wire("load", "b", "uno", "gnd"),
        wire("uno", "5v", "u1", "vcc"), wire("uno", "gnd", "u1", "gnd"),
        wire("uno", "d8", "u1", "1a"), ...chain.slice(1).map(([a], i) => wire("u1", chain[i]![1], "u1", a)),
        wire("u1", chain.at(-1)![1], "uno", "d2"),
      ],
    };
  }

  for (const h of [1e-3, 1e-4, 2e-5, 1e-5]) {
    describe(`stepping ${h * 1e6} us`, () => {
      // Run at the first case, not while the file is collected: a core that declines the circuit throws in a case.
      let ran: { serial: string } | undefined;
      const result = () => (ran ??= run(edges(2), h, 0.075));

      it("interrupts once for each edge", () => {
        expect(lineOf(result().serial, "edges")).toBe("10 20 10");
      });

      it("reads an RC line high when it has charged, wherever in a step the charge begins", () => {
        // 10k and 2 nF: 20 us. The input reads high at 0.6 VCC, 0.916 time constants after the drive: 18.3 us, 293 ticks.
        const [least, most, fell] = lineOf(result().serial, "charge")!.split(" ").map(Number);
        expect(least).toBeGreaterThan(293 * 0.85);
        expect(most).toBeLessThan(293 * 1.2);
        expect(fell).toBe(0);
      });

      it("converts the level the board itself puts on an ADC pin", () => {
        const [high, low] = lineOf(result().serial, "own")!.split(" ").map(Number);
        expect(high).toBeGreaterThan(1000);
        expect(low).toBeLessThan(10);
        expect(result().serial).toContain("done");
      });
    });
  }

  it("keeps its time through a host's shortest steps, which run no instruction", () => {
    // The runner crosses each edge of a clock in a 10 ns step, and a 20 kHz one has an edge in most charges.
    const circuit = edges(2);
    circuit.components.push(part("clk", "clock", ["out", "gnd"], { frequency: 20_000 }), part("rl", "resistor", ["a", "b"], { resistance: 1000 }));
    circuit.wires.push(wire("clk", "out", "rl", "a"), wire("rl", "b", "uno", "gnd"), wire("clk", "gnd", "uno", "gnd"));
    const runner = avrRunningRunner();
    runner.load(circuit);
    let serial = "";
    runner.run({ durationS: 0.075, onSample: () => void (serial += runner.engine.drainSerialOutput().uno ?? "") });
    expect(lineOf(serial, "edges")).toBe("10 20 10");
    const [least, most, fell] = lineOf(serial, "charge")!.split(" ").map(Number);
    expect(least).toBeGreaterThan(293 * 0.85);
    expect(most).toBeLessThan(293 * 1.2);
    expect(fell).toBe(0);
  });

  it("interrupts once for each edge through one to six gates", () => {
    for (const gates of [1, 3, 4, 5]) expect(lineOf(run(edges(gates), 1e-4, 0.05).serial, "edges")).toBe("10 20 10");
    // Six take 120 ns, and the read comes 125 ns after a falling edge: too close to say which level it takes.
    expect(lineOf(run(edges(6), 1e-4, 0.05).serial, "edges")).toMatch(/^10 20 /);
  });
});

describe("drives whose timing is read later", () => {
  const COUNTER_PINS = "/clr,clk,/load,enp,ent,a,b,c,d,qa,qb,qc,qd,rco,gnd,vcc".split(",");
  /** What pin_timing.ino describes. D7 listens to D6's line through 10k, and a clock runs a resistor of its own. */
  function timing(clockHz = 0): SimCircuit {
    const circuit: SimCircuit = {
      components: [
        uno(TIMING),
        part("r", "resistor", ["a", "b"], { resistance: 100_000 }), part("tap", "resistor", ["a", "b"], { resistance: 10_000 }),
        part("c", "capacitor", ["a", "b"], { capacitance: 1e-8 }),
        part("u1", "74ls161", COUNTER_PINS),
      ],
      wires: [
        wire("uno", "d12", "r", "a"), wire("r", "b", "uno", "d6"), wire("c", "a", "uno", "d6"), wire("c", "b", "uno", "gnd"),
        wire("tap", "a", "uno", "d6"), wire("tap", "b", "uno", "d7"),
        ...["/clr", "/load", "enp", "ent", "vcc"].map((pin) => wire("uno", "5v", "u1", pin)),
        ...["a", "b", "c", "d", "gnd"].map((pin) => wire("uno", "gnd", "u1", pin)),
        wire("uno", "d5", "u1", "clk"), ...["qa", "qb", "qc", "qd"].map((pin, i) => wire("u1", pin, "uno", `d${8 + i}`)),
      ],
    };
    if (clockHz > 0) {
      circuit.components.push(part("clk", "clock", ["out", "gnd"], { frequency: clockHz }), part("rl", "resistor", ["a", "b"], { resistance: 1000 }));
      circuit.wires.push(wire("clk", "out", "rl", "a"), wire("rl", "b", "uno", "gnd"), wire("clk", "gnd", "uno", "gnd"));
    }
    return circuit;
  }
  // 1 ms: up through 0.6 VCC in 916 us, 616 us after the first look, and down through it in 511 us.
  const WAIT = 616 * 16;
  const FALL = 511 * 16;

  function expectFalls(serial: string): void {
    const [least, most] = lineOf(serial, "fall")!.split(" ").map(Number);
    expect(least).toBeGreaterThan(FALL * 0.9);
    expect(most).toBeLessThan(FALL * 1.15);
  }

  for (const h of [1e-3, 1e-4, 1e-5]) {
    it(`times a line through a pin that charged it and let go, and counts a burst of clocks, stepping ${h * 1e6} us`, () => {
      const { serial } = run(timing(), h, 0.345);
      const wait = Number(lineOf(serial, "wait"));
      expect(wait).toBeGreaterThan(WAIT * 0.9);
      expect(wait).toBeLessThan(WAIT * 1.2);
      expectFalls(serial);
      expect(lineOf(serial, "count")).toBe("8 8 0 0 8 8 0 0 8 8 0 0");
      expect(serial).toContain("done");
    });
  }

  it("does so in a host run, with a clock on wiring of its own", () => {
    const runner = avrRunningRunner();
    runner.load(timing(2000));
    let serial = "";
    runner.run({ durationS: 0.345, onSample: () => void (serial += runner.engine.drainSerialOutput().uno ?? "") });
    expectFalls(serial);
    expect(lineOf(serial, "count")).toBe("8 8 0 0 8 8 0 0 8 8 0 0");
  });

  it("starts again with a board that is reset", () => {
    const { engine } = run(timing(), 1e-4, 0.0022);
    engine.resetArduino("uno");
    let serial = "";
    // EDGEIC5: a reset board runs its sketch after the ATmega328P's start-up from reset (AVR_START_UP_S).
    for (let i = 0; i < 3450 + Math.ceil(AVR_START_UP_S / 1e-4); i++) {
      engine.step(1e-4);
      serial += engine.drainSerialOutput().uno ?? "";
    }
    expect(Number(lineOf(serial, "wait"))).toBeLessThan(WAIT * 1.2);
    expectFalls(serial);
  });

  it("lets the line charge while the board is stopped at a breakpoint", () => {
    // UNJUDGED2 (b): D12 driving high is read off its net (above half of VCC), the stop address off the board's own
    // debug snapshot (a byte address on both engines). Reference: the closed form above (tau 1 ms, 0.6 VCC at 916 us),
    // so a line left charging for the 1.2 ms of the stop is past the read level when the board resumes.
    const engine = avrRunningEngine();
    engine.load(timing());
    const d12 = engine.getNetIdForPin("uno", "d12")!;
    while ((engine.getNetV()[d12] ?? 0) < 2.5) engine.step(1e-5);
    engine.setMcuBreakpoints("uno", [engine.mcuDebugSnapshot("uno")!.pc]);
    for (let i = 0; i < 12; i++) engine.step(1e-4);
    expect(engine.pausedMcus().uno).toBeDefined();
    engine.setMcuBreakpoints("uno", []);
    engine.resumeMcu("uno");
    let serial = "";
    for (let i = 0; i < 100; i++) {
      engine.step(1e-4);
      serial += engine.drainSerialOutput().uno ?? "";
    }
    expect(Number(lineOf(serial, "wait"))).toBeLessThan(200);
  });
});

describe("drives on several groups of wiring at once", () => {
  /** What pin_groups.ino describes. */
  function groups(hex = GROUPS): SimCircuit {
    const ohms = (id: string, resistance: number) => part(id, "resistor", ["a", "b"], { resistance });
    const farads = (id: string, capacitance: number) => part(id, "capacitor", ["a", "b"], { capacitance });
    /** D`from` to D`to` through `r`, with `c` from there to ground. */
    const line = (r: string, c: string, from: number, to: number) => [
      wire("uno", `d${from}`, r, "a"), wire(r, "b", "uno", `d${to}`), wire(c, "a", "uno", `d${to}`), wire(c, "b", "uno", "gnd"),
    ];
    return {
      components: [
        uno(hex),
        ohms("r2", 10_000), farads("c2", 2.86e-8),
        ohms("r3", 1000), farads("c3", 1e-7), ohms("rg", 100),
        ohms("r4", 10_000), farads("c4", 2e-8),
        part("u1", "74ls161", "/clr,clk,/load,enp,ent,a,b,c,d,qa,qb,qc,qd,rco,gnd,vcc".split(",")),
      ],
      wires: [
        ...line("r2", "c2", 7, 2), ...line("r3", "c3", 9, 10), wire("rg", "a", "uno", "d10"), wire("rg", "b", "uno", "gnd"),
        ...line("r4", "c4", 5, 6), wire("uno", "d3", "uno", "d4"),
        ...["/clr", "/load", "enp", "ent", "vcc"].map((pin) => wire("uno", "5v", "u1", pin)),
        ...["a", "b", "c", "d", "gnd"].map((pin) => wire("uno", "gnd", "u1", pin)),
        wire("uno", "d12", "u1", "clk"), ...["qa", "qb", "qc", "qd"].map((pin, i) => wire("u1", pin, "uno", `a${1 + i}`)),
      ],
    };
  }

  for (const h of [1e-3, 1e-4, 2e-5]) {
    it(`keeps each group's own time and count, stepping ${h * 1e6} us`, () => {
      const { serial } = run(groups(), h, 0.085);
      const [rises, fell, least, most] = lineOf(serial, "group")!.split(" ").map(Number);
      expect.soft([rises, fell]).toEqual([10, 0]);
      expect.soft(least).toBeGreaterThan(262 * 16 * 0.95);
      expect.soft(most).toBeLessThan(262 * 16 * 1.2);
      for (const ticks of lineOf(serial, "again")!.split(" ").map(Number)) {
        expect.soft(ticks).toBeGreaterThan(183 * 16 * 0.95);
        expect.soft(ticks).toBeLessThan(183 * 16 * 1.2);
      }
      expect.soft(lineOf(serial, "jumper")).toBe("0");
      expect.soft(lineOf(serial, "burst")).toBe("13 10 7 4");
      expect.soft(serial).toContain("done");
    });
  }

  for (const h of [1e-3, 1e-4, 2e-5]) {
    it(`reads a counter right while another line is toggled and read all the time, stepping ${h * 1e6} us`, () => {
      const { serial } = run(groups(ASIDE), h, 0.46);
      expect.soft(lineOf(serial, "aside")).toBe("0");
      expect.soft(lineOf(serial, "rarely")).toBe("0");
      expect.soft(lineOf(serial, "edges")).toBe("16");
      const [least, most] = lineOf(serial, "charge")!.split(" ").map(Number);
      expect.soft(least).toBeGreaterThan(262 * 16 * 0.95);
      expect.soft(most).toBeLessThan(262 * 16 * 1.2);
      expect.soft(serial).toContain("done");
    });
  }
});

describe("an HC-SR04, which hears its TRIG only in the steps the engine commits", () => {
  it("has its echo read as the committed circuit gives it, at the engine's longest step for it", () => {
    const circuit: SimCircuit = {
      components: [uno(ECHO), part("s1", "hcsr04", ["vcc", "trig", "echo", "gnd"], { distanceCm: 10 })],
      wires: [
        wire("uno", "5v", "s1", "vcc"), wire("uno", "gnd", "s1", "gnd"), wire("uno", "d3", "s1", "trig"), wire("s1", "echo", "uno", "d4"),
      ],
    };
    const widths = run(circuit, 2.4e-4, 0.16).serial.trim().split("\r\n");
    expect(widths.pop()).toBe("done");
    expect(widths).toHaveLength(5);
    // 10 cm and back is 583 us, seen here in whole steps.
    for (const width of widths.slice(1)) expect(Math.abs(Number(width) - 583)).toBeLessThan(240);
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
  beforeAll(() => {
    setMcuFirmware("raspberry_pi_pico", new Uint8Array(readFileSync(join(__dirname, "../../fixtures/firmware/pico-micropython.uf2"))));
    setRp2040Module(RP2040Mcu);
  });

  const pico = (script: string): Component => (
    { id: "pico", kind: "raspberry_pi_pico", pins: [...new RP2040Mcu().ioPins, "3v3", "gnd"].map((id) => ({ id })), params: { vcc: 3.3, script: script.replaceAll("\n", "\r\n") } }
  );

  /** Runs until the program has printed what `got` looks for. */
  function printed(circuit: SimCircuit, got: RegExp): RegExpExecArray {
    const engine = avrRunningEngine();
    engine.load(circuit);
    const serial = () => (engine as unknown as { state: { arduinos: Map<string, { _serialOut: string }> } }).state.arduinos.get("pico")!._serialOut;
    for (let i = 0; i < 1000 && !got.test(serial()); i++) engine.step(1e-3);
    return got.exec(serial())!;
  }

  it("reads a two-bit counter, an inverter and a charging line from MicroPython", () => {
    const [, counter, inverter, charge] = printed({
      components: [
        pico(`
from machine import Pin
import time
ck = Pin(2, Pin.OUT, value=0); q1 = Pin(3, Pin.IN); q2 = Pin(4, Pin.IN); y = Pin(5, Pin.IN)
clr = Pin(6, Pin.OUT, value=0); clr.value(1)
counter = inverter = 0
for k in range(1, 61):
    ck.value(1)
    inverter += y.value() != 0
    ck.value(0)
    inverter += y.value() != 1
    # The second stage is clocked by the first one's output.
    counter += (q1.value() | q2.value() << 1) != ((k & 1) | ((k + 1 >> 1 & 1) << 1))
    if k % 7 == 0: time.sleep_us(130)
o = Pin(12, Pin.OUT, value=0); i = Pin(13, Pin.IN)
time.sleep_ms(2)
t = time.ticks_us(); o.value(1)
while not i.value(): pass
print('GOT %d %d %d.' % (counter, inverter, time.ticks_diff(time.ticks_us(), t)))
`),
        part("f", "74hc74", "clr1_n,d1,clk1,pre1_n,q1,q1_n,gnd,q2_n,q2,pre2_n,clk2,d2,clr2_n,vcc".split(",")),
        part("g", "74hc14", "1a,1y,2a,2y,3a,3y,gnd,4y,4a,5y,5a,6y,6a,vcc".split(",")),
        part("r", "resistor", ["a", "b"], { resistance: 10_000 }), part("c", "capacitor", ["a", "b"], { capacitance: 1e-8 }),
      ],
      wires: [
        ...["f", "g"].flatMap((chip) => [wire("pico", "3v3", chip, "vcc"), wire("pico", "gnd", chip, "gnd")]),
        wire("pico", "gp2", "f", "clk1"), wire("f", "q1", "f", "clk2"), wire("f", "q1_n", "f", "d1"), wire("f", "q2_n", "f", "d2"),
        ...["pre1_n", "pre2_n"].map((pin) => wire("pico", "3v3", "f", pin)), ...["clr1_n", "clr2_n"].map((pin) => wire("pico", "gp6", "f", pin)),
        wire("f", "q1", "pico", "gp3"), wire("f", "q2", "pico", "gp4"), wire("pico", "gp2", "g", "1a"), wire("g", "1y", "pico", "gp5"),
        wire("pico", "gp12", "r", "a"), wire("r", "b", "c", "a"), wire("c", "b", "pico", "gnd"), wire("c", "a", "pico", "gp13"),
      ],
    }, /GOT (\d+) (\d+) (\d+)\./);
    expect([counter, inverter]).toEqual(["0", "0"]);
    // 100 us to 63 % of 3.3 V; without the reads being followed it is the rest of a 1 ms step or a whole one.
    expect(Number(charge)).toBeGreaterThan(80);
    expect(Number(charge)).toBeLessThan(180);
  }, 60_000);

  it("reads a jumper, a button matrix and an ADC divider from MicroPython", () => {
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
`;
    const button = (id: string, closed: number) => part(id, "push_button", ["a", "b"], { closed });
    const circuit: SimCircuit = {
      components: [
        pico(script),
        button("b0", 0), button("b1", 0), button("b2", 1), button("b3", 0),
        part("ra", "resistor", ["a", "b"], { resistance: 10_000 }), part("rb", "resistor", ["a", "b"], { resistance: 10_000 }),
      ],
      wires: [
        wire("pico", "gp2", "pico", "gp3"),
        ...[0, 1, 2, 3].flatMap((k) => [wire("pico", `gp${4 + (k % 2)}`, `b${k}`, "a"), wire("pico", `gp${6 + (k >> 1)}`, `b${k}`, "b")]),
        wire("pico", "gp8", "ra", "a"), wire("ra", "b", "pico", "gp26"), wire("rb", "a", "pico", "gp26"), wire("rb", "b", "pico", "gnd"),
      ],
    };
    const [, wireByte, held, high, low] = printed(circuit, /GOT (\w+) (\[\d*\]) (\d+) (\d+)\./);
    expect(wireByte).toBe("B2");
    expect(held).toBe("[2]");
    expect(Number(high)).toBeGreaterThan(32_000);
    expect(Number(high)).toBeLessThan(33_000);
    expect(Number(low)).toBeLessThan(100);
  }, 60_000);
});

describe("a Pico core's single-pin reads", () => {
  it("asks for the pin alone where a PIO's WAIT and JMP PIN read it, and once for the whole bank", () => {
    const mcu = new RP2040Mcu();
    const reads: Array<readonly string[]> = [];
    mcu.setStepPinSync({
      beforePinRead: (pins) => void reads.push(pins), beforeAdcSample: () => {}, driveChanged: () => {}, stepBegins: () => {},
    });
    const chip = (mcu as unknown as { rp2040: { gpioValues: number; gpio: Array<{ inputValue: boolean }> } }).rp2040;
    void chip.gpio[3]!.inputValue;
    expect(reads).toEqual([["gp3"]]);
    void chip.gpioValues;
    expect(reads.slice(1)).toEqual([mcu.ioPins]);
  });
});

describe("a waveform on wiring the program drives", () => {
  it("is followed inside a step, not read once", () => {
    // UNJUDGED2 (b): sine_edges.ino counts D8's level changes by pin change interrupt over 20 ms of its own clock and
    // prints them; D2 is held low, through 100k, and a 1 kHz 2.5 +- 2.5 V sine reaches D8 through 1k. Reference (closed
    // form): D8 = 100/101 of the sine, which crosses the input's thresholds (ATmega328P VIL 0.3 VCC, VIH 0.6 VCC, Atmel
    // 7810D-AVR-01/15 table 28-1) once up and once down a period: 40 changes in 20 ms, one either way for the window's
    // phase. Read once a step, D8 would show one level a step.
    const engine = avrRunningEngine();
    engine.load({
      components: [
        uno(fixture("sine_edges")), part("r", "resistor", ["a", "b"], { resistance: 100_000 }), part("rg", "resistor", ["a", "b"], { resistance: 1000 }),
        part("gen", "signal_gen", ["pos", "neg"], { frequency: 1000, amplitude: 2.5, offset: 2.5 }),
      ],
      wires: [
        wire("uno", "d2", "r", "a"), wire("r", "b", "uno", "d8"), wire("gen", "pos", "rg", "a"), wire("rg", "b", "uno", "d8"),
        wire("gen", "neg", "uno", "gnd"),
      ],
    });
    let serial = "";
    for (let i = 0; i < 40 && !/E \d+\r?\n/.test(serial); i++) {
      engine.step(1e-3);
      serial += engine.drainSerialOutput().uno ?? "";
    }
    const changes = Number(/E (\d+)/.exec(serial)?.[1]);
    expect(changes).toBeGreaterThanOrEqual(39);
    expect(changes).toBeLessThanOrEqual(41);
  });
});

describe("drives and reads at set times", () => {
  type Ops = ConstructorParameters<typeof ScriptedMcu>[0];
  const drive = (t: number, pin: string, high: boolean): Ops[number] => ({ t, do: "drive", pin, state: high ? "out-high" : "out-low" });
  const read = (t: number, pin: string): Ops[number] => ({ t, do: "read", pin, kind: "gate" });

  function scripted(circuit: SimCircuit, ops: Ops): { engine: SimEngine; board: ScriptedMcu } {
    const engine = avrRunningEngine();
    engine.load(circuit);
    const board = new ScriptedMcu([...ops].sort((a, b) => a.t - b.t), true);
    (engine as unknown as { state: { arduinos: Map<string, MicrocontrollerCore> } }).state.arduinos.set("uno", board);
    return { engine, board };
  }
  const levels = (board: ScriptedMcu) => board.reads.map(({ value }) => value);

  /** D13 clocks a 74LS161 whose outputs are on D2-D5. */
  const counting: SimCircuit = {
    components: [uno(BLINK), part("u1", "74ls161", "/clr,clk,/load,enp,ent,a,b,c,d,qa,qb,qc,qd,rco,gnd,vcc".split(","))],
    wires: [
      ...["/clr", "/load", "enp", "ent", "vcc"].map((pin) => wire("uno", "5v", "u1", pin)),
      ...["a", "b", "c", "d", "gnd"].map((pin) => wire("uno", "gnd", "u1", pin)),
      wire("uno", "d13", "u1", "clk"), ...["qa", "qb", "qc", "qd"].map((pin, i) => wire("u1", pin, "uno", `d${2 + i}`)),
    ],
  };
  const clock = (t: number) => [drive(t, "d13", true), drive(t + 2e-6, "d13", false)];

  for (const failing of [1, 3]) {
    it(`counts each clock once when ${failing} solve${failing > 1 ? "s" : ""} in a row fail`, () => {
      const clocks = Array.from({ length: 12 }, (_, i) => 10.03e-3 + i * 3.1e-4);
      const ops = [drive(0, "d13", false), ...clocks.flatMap((t) => [...clock(t), read(t + 4e-6, "d2")])];
      ops.push(...[2, 3, 4, 5].map((pin) => read(17e-3 + pin * 1e-6, `d${pin}`)));
      for (const h of [1e-3, 1e-4]) {
        for (let failsAt = 1; failsAt < 60; failsAt += 4) {
          const { engine, board } = scripted(counting, ops);
          engine.step(h);
          const { _pinSyncs } = engine as unknown as { _pinSyncs: Map<string, { host: { solve(h: number, afterChange: boolean): boolean } }> };
          const { host } = _pinSyncs.get("uno")!;
          const solve = host.solve;
          let solves = 0;
          host.solve = (span, afterChange) => solve(span, afterChange) && (++solves < failsAt || solves >= failsAt + failing);
          while (engine.simTime < 18e-3) engine.step(h);
          expect.soft([h, failsAt, ...levels(board).slice(-4)]).toEqual([h, failsAt, 0, 0, 1, 1]);
        }
      }
    });
  }

  it("keeps a burst apart that short steps divide between them, on its way through an inverter to a counter", () => {
    // 55 clocks that are the first the program does with the pin, 100 ms in, are placed in the steps after: here some
    // 20 to a step.
    const circuit: SimCircuit = {
      components: [...counting.components, part("u2", "74ls04", LS04_PINS)],
      wires: [
        ...counting.wires.filter(({ from_pin }) => from_pin !== "d13"), wire("uno", "5v", "u2", "vcc"), wire("uno", "gnd", "u2", "gnd"),
        wire("uno", "d13", "u2", "1a"), wire("u2", "1y", "u1", "clk"),
      ],
    };
    // Each has an edge 5 ns before the first of them ends, less than the inverter takes.
    for (const short of [9.005e-6, 9.205e-6, 9.405e-6, 9.605e-6]) {
      const ops: Ops[number][] = [];
      for (let i = 0; i < 55; i++) ops.push(drive(0.1105 + i * 2e-6, "d13", false), drive(0.1105 + i * 2e-6 + 1e-6, "d13", true));
      ops.push(...[2, 3, 4, 5].map((pin) => read(0.113 + pin * 1e-6, `d${pin}`)));
      const { engine, board } = scripted(circuit, ops);
      while (engine.simTime < 0.111 - 1e-9) engine.step(1e-3);
      for (let i = 0; i < 4; i++) engine.step(short);
      while (engine.simTime < 0.114) engine.step(1e-3);
      expect.soft([short, ...levels(board)]).toEqual([short, 1, 1, 1, 0]);
    }
  });

  it("follows a line whose charge begins as a step does", () => {
    // 5 V into 100 us passes the pin's 3 V after 92 us.
    const { engine, board } = scripted({
      components: [uno(BLINK), part("r", "resistor", ["a", "b"], { resistance: 10_000 }), part("c", "capacitor", ["a", "b"], { capacitance: 1e-8 })],
      wires: [wire("uno", "d7", "r", "a"), wire("r", "b", "uno", "d8"), wire("c", "a", "uno", "d8"), wire("c", "b", "uno", "gnd")],
    }, [2, 5, 8].flatMap((ms) => [drive(ms * 1e-3, "d7", true), read(ms * 1e-3 + 4e-5, "d8"), read(ms * 1e-3 + 1.1e-4, "d8"), drive(ms * 1e-3 + 1.5e-3, "d7", false)]));
    for (let i = 0; i < 12; i++) engine.step(1e-3);
    expect(levels(board)).toEqual([0, 1, 0, 1, 0, 1]);
  });

  it("starts a line's charge when the pin that held it lets go, after long doing so without a read", () => {
    // 1 ms from 0 V passes 3 V after 0.92 ms. The pin lets go in the middle of a step.
    const ops = Array.from({ length: 201 }, (_, i): Ops[number] => ({ t: 0.09 + i * 4e-4, do: "drive", pin: "d7", state: i % 2 === 0 ? "out-low" : "input" }));
    const letGo = 0.1705;
    ops.push({ t: letGo, do: "drive", pin: "d7", state: "input" }, read(letGo + 7e-4, "d7"), read(letGo + 1.2e-3, "d7"));
    const { engine, board } = scripted({
      components: [uno(BLINK), part("r", "resistor", ["a", "b"], { resistance: 10_000 }), part("c", "capacitor", ["a", "b"], { capacitance: 1e-7 })],
      wires: [wire("uno", "5v", "r", "a"), wire("r", "b", "uno", "d7"), wire("c", "a", "uno", "d7"), wire("c", "b", "uno", "gnd")],
    }, ops);
    while (engine.simTime < 0.173) engine.step(1e-3);
    expect(levels(board)).toEqual([0, 1]);
  });

  it("sees a comparator answer a slow line in the step after the drive", () => {
    // The line passes the comparator's 2.5 V 69 us after the drive.
    const circuit: SimCircuit = {
      components: [
        uno(BLINK), part("k", "lm393", "1,2,3,4,5,6,7,8".split(",")), part("c", "capacitor", ["a", "b"], { capacitance: 1e-8 }),
        ...[["r", 10_000], ["upper", 10_000], ["lower", 10_000], ["pull", 4700]].map(([id, ohms]) => part(String(id), "resistor", ["a", "b"], { resistance: Number(ohms) })),
      ],
      wires: [
        wire("uno", "5v", "k", "8"), wire("uno", "gnd", "k", "4"), wire("uno", "d2", "r", "a"), wire("r", "b", "k", "3"), wire("c", "a", "k", "3"), wire("c", "b", "uno", "gnd"),
        wire("uno", "5v", "upper", "a"), wire("upper", "b", "k", "2"), wire("lower", "a", "k", "2"), wire("lower", "b", "uno", "gnd"),
        wire("uno", "5v", "pull", "a"), wire("pull", "b", "k", "1"), wire("k", "1", "uno", "d3"),
      ],
    };
    const starts = Array.from({ length: 10 }, (_, i) => 10e-3 + i * 1.337e-3);
    const { engine, board } = scripted(circuit, starts.flatMap((t, i) => [drive(t, "d2", i % 2 === 0), read(t + 6e-5, "d3"), read(t + 8e-5, "d3")]));
    while (engine.simTime < 0.024) engine.step(1e-4);
    expect(levels(board)).toEqual(starts.flatMap((_, i) => [i % 2, 1 - (i % 2)]));
  });

  it("adds next to nothing to a comparator in a feedback loop, which changes its mind at every solve", () => {
    // A comparator where an op-amp belongs: it holds a follower's output at a setpoint from D3, and A0 watches it.
    const ohms = { r1: 10_000, r2: 10_000, pull: 4700, load: 470 };
    const circuit: SimCircuit = {
      components: [
        uno(BLINK), part("k", "lm393", "1,2,3,4,5,6,7,8".split(",")), part("c", "capacitor", ["a", "b"], { capacitance: 1e-5 }),
        part("q", "bjt_npn", ["c", "b", "e"], { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1 }),
        ...Object.entries(ohms).map(([id, resistance]) => part(id, "resistor", ["a", "b"], { resistance })),
      ],
      wires: [
        wire("uno", "5v", "k", "8"), wire("uno", "gnd", "k", "4"), wire("uno", "d3", "r1", "a"), wire("r1", "b", "k", "3"), wire("r2", "a", "k", "3"), wire("r2", "b", "uno", "gnd"),
        wire("uno", "5v", "pull", "a"), wire("pull", "b", "k", "1"), wire("k", "1", "q", "b"), wire("uno", "5v", "q", "c"), wire("q", "e", "k", "2"),
        wire("q", "e", "load", "a"), wire("load", "b", "uno", "gnd"), wire("q", "e", "c", "a"), wire("c", "b", "uno", "gnd"), wire("q", "e", "uno", "a0"),
      ],
    };
    const { engine } = scripted(circuit, [drive(2e-3, "d3", true)]);
    while (engine.simTime < 0.03) engine.step(1e-4);
    expect(engine.electricalSolveCount).toBeLessThan(2 * 300);
  });

  it("counts a board's own clocks however many drives the board before it makes", () => {
    // Each board clocks a 74LS161 through an inverter: the first at 500 kHz, more than its solves allow, the second at 50 kHz.
    const components: Component[] = [];
    const wires = [wire("fast", "gnd", "slow", "gnd")];
    for (const board of ["fast", "slow"]) {
      components.push(uno(BLINK, board), part(`${board}_n`, "74ls161", "/clr,clk,/load,enp,ent,a,b,c,d,qa,qb,qc,qd,rco,gnd,vcc".split(",")), part(`${board}_g`, "74ls04", LS04_PINS));
      wires.push(
        ...["/clr", "/load", "enp", "ent", "vcc"].map((pin) => wire(board, "5v", `${board}_n`, pin)), ...["a", "b", "c", "d", "gnd"].map((pin) => wire(board, "gnd", `${board}_n`, pin)),
        wire(board, "5v", `${board}_g`, "vcc"), wire(board, "gnd", `${board}_g`, "gnd"), wire(board, "d11", `${board}_g`, "1a"), wire(`${board}_g`, "1y", `${board}_n`, "clk"),
        wire(`${board}_n`, "qa", board, "a5"),
      );
    }
    const count = (clocks: Record<string, number>): number => {
      const engine = avrRunningEngine();
      engine.load({ components, wires });
      for (const [board, hz] of [["fast", 5e5], ["slow", 5e4]] as const) {
        const ops = [drive(1e-6, "d11", false)];
        for (let k = 0; k < clocks[board]!; k++) ops.push(drive(2.013e-3 + k / hz, "d11", true), drive(2.013e-3 + (k + 0.5) / hz, "d11", false));
        (engine as unknown as { state: { arduinos: Map<string, MicrocontrollerCore> } }).state.arduinos.set(board, new ScriptedMcu(ops, true));
      }
      for (let i = 0; i < 40; i++) engine.step(1e-4);
      return (engine as unknown as { state: { icState: Map<string, { count: number }> } }).state.icState.get("slow_n")!.count;
    };
    const start = count({ fast: 0, slow: 0 });
    for (const slow of [75, 76]) expect.soft([slow, (count({ fast: 750, slow }) - start + 16) % 16]).toEqual([slow, slow % 16]);
  });

  it("goes back to one solve a step for chips a program only writes to, however long it rests between bursts", () => {
    // A byte into a 74HC595 and a latch, every so often, as a sketch with a delay() in its loop sends it.
    const circuit: SimCircuit = {
      components: [uno(BLINK), part("s", "74hc595", "qb,qc,qd,qe,qf,qg,qh,gnd,qh2,/srclr,srclk,rclk,/oe,ser,qa,vcc".split(","))],
      wires: [
        ...["vcc", "/srclr"].map((pin) => wire("uno", "5v", "s", pin)), ...["gnd", "/oe"].map((pin) => wire("uno", "gnd", "s", pin)),
        wire("uno", "d11", "s", "ser"), wire("uno", "d12", "s", "srclk"), wire("uno", "d8", "s", "rclk"),
      ],
    };
    for (const [h, rest] of [[1e-3, 5e-4], [1e-3, 1.5e-3], [1e-3, 5e-3], [1e-3, 2e-2], [1e-4, 1.3e-3], [1e-4, 5e-3]] as const) {
      const ops: Array<Ops[number]> = [];
      for (let t = 5e-3; t < 0.2; t += rest + 1e-4) {
        for (let k = 0; k < 8; k++) ops.push(drive(t + k * 8e-6, "d11", k % 3 === 0), drive(t + k * 8e-6 + 2e-6, "d12", true), drive(t + k * 8e-6 + 4e-6, "d12", false));
        ops.push(drive(t + 7e-5, "d8", true), drive(t + 7.4e-5, "d8", false));
      }
      const { engine } = scripted(circuit, ops);
      const steps = Math.round(0.1 / h);
      for (let i = 0; i < steps; i++) engine.step(h);
      const before = engine.electricalSolveCount;
      for (let i = 0; i < steps; i++) engine.step(h);
      expect.soft([h, rest, engine.electricalSolveCount - before]).toEqual([h, rest, steps]);
    }
  });

  // Their models talk to the board's own bus, or to its pin, and put nothing on the lines but a DHT's pull-up.
  const TALKERS: Array<[kind: string, clock: string | null, data: string, params: Record<string, number>]> = [
    ["ssd1306", "scl", "sda", { address: 0x3c, height: 64 }], ["bmp280", "scl", "sda", { address: 0x77 }], ["dht", null, "data", { variant: 22 }],
  ];
  for (const [kind, clock, data, params] of TALKERS) {
    const circuit: SimCircuit = {
      components: [
        uno(BLINK), part("m", kind, ["gnd", "vcc", ...(clock ? [clock] : []), data], params),
        ...["r1", "r2"].map((id) => part(id, "resistor", ["a", "b"], { resistance: 4700 })),
      ],
      wires: [
        wire("uno", "5v", "m", "vcc"), wire("uno", "gnd", "m", "gnd"), wire("uno", "d2", "m", data), ...(clock ? [wire("uno", "d3", "m", clock)] : []),
        wire("uno", "5v", "r1", "a"), wire("r1", "b", "uno", "d2"), wire("uno", "5v", "r2", "a"), wire("r2", "b", "uno", "d3"),
      ],
    };
    /** The program pulls each line low and lets it go, as software I2C does, at 100 kHz. */
    const bus = (acknowledge: boolean): Ops => Array.from({ length: 2000 }, (_, k): Ops => {
      const t = 5e-3 + k * 1e-5;
      return [
        { t, do: "drive", pin: "d2", state: k % 3 ? "input" : "out-low" }, { t: t + 3e-6, do: "drive", pin: "d3", state: "input" },
        ...(acknowledge && k % 9 < 2 ? [read(t + 5e-6, "d2")] : []), { t: t + 7e-6, do: "drive", pin: "d3", state: "out-low" },
      ];
    }).flat();

    it(`adds no solve to a line driven by hand to a ${kind}, and reads it as its drive leaves it`, () => {
      const written = scripted(circuit, bus(false)).engine;
      for (let i = 0; i < 300; i++) written.step(1e-4);
      expect(written.electricalSolveCount).toBeLessThanOrEqual(1 + 300);
      const { engine, board } = scripted(circuit, bus(true));
      for (let i = 0; i < 300; i++) engine.step(1e-4);
      expect(levels(board)).toEqual(Array.from({ length: 446 }, (_, i) => i % 2));
      // Each of the four patterns the two lines take has one answer in a step.
      expect(engine.electricalSolveCount).toBeLessThanOrEqual(1 + 300 * 5);
    });
  }

  it("interrupts once for each edge of a clock that shares wiring with a pin the program drives", () => {
    // 1 kHz on D2, gated with D7 to D3. It is D3 the program reads; D2 only interrupts.
    const circuit: SimCircuit = {
      components: [uno(BLINK), part("g", "74ls08", "1a,1b,1y,2a,2b,2y,gnd,3y,3a,3b,4y,4a,4b,vcc".split(",")), part("ck", "clock_gen", ["out", "gnd"], { frequency: 1000, duty: 0.5 })],
      wires: [
        wire("uno", "5v", "g", "vcc"), wire("uno", "gnd", "g", "gnd"), wire("ck", "gnd", "uno", "gnd"), wire("ck", "out", "g", "1a"),
        wire("uno", "d7", "g", "1b"), wire("g", "1y", "uno", "d3"), wire("ck", "out", "uno", "d2"),
      ],
    };
    for (const t of [20.481e-3, 21.481e-3, 23.481e-3]) {
      const { engine, board } = scripted(circuit, [drive(0, "d7", false), drive(t, "d7", true), ...[1, 2, 3, 4, 5].map((k) => read(t + k * 2e-5 - 1.7e-5, "d3"))]);
      const line = scripted(circuit, []);
      for (let n = 0; n < 1200; n++) (engine.step(5e-5), line.engine.step(5e-5));
      expect.soft([t, board.edges.get("d2")]).toEqual([t, line.board.edges.get("d2")]);
    }
  });
});

describe("what the synchronising solves leave alone", () => {
  /** D5 toggles into 1k and 100 nF, read on D6; `synced` off runs the board as it ran before. */
  function toggling(synced: boolean, hex = TOGGLE, wires: SimCircuit["wires"] = [], load: "capacitor" | "resistor" = "capacitor"): SimEngine {
    const engine = avrRunningEngine();
    engine.load({
      components: [uno(hex), part("r", "resistor", ["a", "b"], { resistance: 1000 }), part("c", load, ["a", "b"], { capacitance: 1e-7, resistance: 1000 })],
      wires: [wire("uno", "d5", "r", "a"), wire("r", "b", "uno", "d6"), wire("c", "a", "uno", "d6"), wire("c", "b", "uno", "gnd"), ...wires],
    });
    const mcu = (engine as unknown as { state: { arduinos: Map<string, { setStepPinSync?: unknown }> } }).state.arduinos.get("uno")!;
    if (!synced) mcu.setStepPinSync = undefined;
    return engine;
  }

  it("leaves a circuit with no memory as the step solved it", () => {
    const [synced, plain] = [toggling(true, TOGGLE, [], "resistor"), toggling(false, TOGGLE, [], "resistor")];
    for (let i = 0; i < 50; i++) {
      synced.step(1e-4);
      plain.step(1e-4);
      const [state, expected] = [synced.saveState(), plain.saveState()];
      // How long the solve took on this machine.
      state.solverDiagnostics!.lastSolveUs = expected.solverDiagnostics!.lastSolveUs;
      expect(state).toEqual(expected);
    }
    expect(synced.electricalSolveCount).toBeGreaterThan(plain.electricalSolveCount);
  });

  it("puts the drives on a capacitor in the committed circuit where the program made them", () => {
    // 5 V into 1 ms from 300 us before the end of a 1 ms step on: 1.30 V there, where a drive that waits for the next
    // step leaves 0 V.
    const engine = avrRunningEngine();
    engine.load({
      components: [uno(BLINK), part("r", "resistor", ["a", "b"], { resistance: 10_000 }), part("c", "capacitor", ["a", "b"], { capacitance: 1e-7 })],
      wires: [wire("uno", "d5", "r", "a"), wire("r", "b", "uno", "d6"), wire("c", "a", "uno", "d6"), wire("c", "b", "uno", "gnd")],
    });
    const { state } = engine as unknown as { state: { arduinos: Map<string, MicrocontrollerCore> } };
    state.arduinos.set("uno", new ScriptedMcu([
      { t: 7e-4, do: "drive", pin: "d5", state: "out-high" },
      { t: 7e-4 + 1e-6, do: "read", pin: "d6", kind: "rc" },
    ], true));
    engine.step(1e-3);
    expect(engine.simTime).toBe(1e-3);
    expect(engine.getNetV()[engine.getNetIdForPin("uno", "d6")!]).toBeCloseTo(5 * (1 - Math.exp(-0.3)), 1);
  });

  it("caps the solves of a loop that toggles a pin and reads one behind a capacitor", () => {
    const engine = toggling(true);
    const before = engine.electricalSolveCount;
    for (let i = 0; i < 20; i++) {
      const start = engine.electricalSolveCount;
      engine.step(1e-4);
      // A step may add what earlier ones saved, up to one step's worth; the first has that much to begin with.
      expect(engine.electricalSolveCount - start).toBeLessThanOrEqual(2 + 3 * SOLVES_PER_100US);
    }
    expect(engine.electricalSolveCount - before).toBeLessThanOrEqual(20 * 1.2 * SOLVES_PER_100US);
  });

  it("caps the solves of a read after two thousand toggles", () => {
    const engine = toggling(true, BURSTS, [wire("uno", "d2", "uno", "gnd")]);
    for (let i = 0; i < 6; i++) {
      const before = engine.electricalSolveCount;
      engine.step(1e-3);
      expect(engine.electricalSolveCount - before).toBeLessThanOrEqual(1 + 20 * SOLVES_PER_100US);
    }
  });

  it("adds no solve to a program that toggles a pin through its PIN register and reads none", () => {
    const engine = toggling(true, BURSTS, [wire("uno", "d2", "uno", "5v")]);
    // It reads its strap pin once at the start; 50 ms after that its reads are no longer expected.
    for (let i = 0; i < 60; i++) engine.step(1e-3);
    const before = engine.electricalSolveCount;
    for (let i = 0; i < 5; i++) engine.step(1e-3);
    expect(engine.electricalSolveCount - before).toBe(5);
  });

  it("adds no solve to a program that reads nothing it drives", () => {
    const engine = avrRunningEngine();
    engine.load(matrix("5", BLINK));
    const before = engine.electricalSolveCount;
    for (let i = 0; i < 100; i++) engine.step(1e-4);
    expect(engine.electricalSolveCount - before).toBe(100);
  });

  it("bounds the solves a scan with no wait adds to a step", () => {
    const engine = avrRunningEngine();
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
