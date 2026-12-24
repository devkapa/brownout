/**
 * A Pico PWM slice counting what is on its B pin: edges (a frequency counter, a tachometer) or the time the pin is
 * high (a pulse width or duty cycle meter). RP2040 datasheet 4.5.2.5 and the PWM register list, 4.5.3.
 *
 * The register tests write what the pico-sdk's pwm_init(), gpio_set_function() and pwm_set_enabled() write, in their
 * order.
 */
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { RP2040Mcu } from "../../../src/sim/engine/rp2040.js";
import { setMcuFirmware, setRp2040Module, type StepPinSync } from "../../../src/sim/engine/mcu.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

setMcuFirmware(
  "raspberry_pi_pico",
  new Uint8Array(readFileSync(fileURLToPath(new URL("../../fixtures/firmware/pico-micropython.uf2", import.meta.url)))),
);
setRp2040Module(RP2040Mcu);

const PWM_BASE = 0x40050000;
const CSR = 0x00;
const DIV = 0x04;
const CTR = 0x08;
const CC = 0x0c;
const TOP = 0x10;
const PWM_EN = PWM_BASE + 0xa0;
const PWM_INTR = PWM_BASE + 0xa4;
const PWM_INTE = PWM_BASE + 0xa8;
const XOR = 0x1000;
const IO_BANK0_BASE = 0x40014000;
const PADS_BANK0_BASE = 0x4001c000;
const FUNC_SIO = 5;
const FUNC_PWM = 4;
const FUNC_NULL = 0x1f;

const EN = 1;
const PH_CORRECT = 1 << 1;
const GATED = 1 << 4;
const RISING = 2 << 4;
const FALLING = 3 << 4;

interface Registers {
  readUint32(address: number): number;
  writeUint32(address: number, value: number): void;
  readonly clkSys: number;
}
const registers = (mcu: RP2040Mcu) => (mcu as unknown as { rp2040: Registers }).rp2040;
const tick = (mcu: RP2040Mcu, nanos: number) =>
  (mcu as unknown as { sim: { clock: { tick(nanos: number): void } } }).sim.clock.tick(nanos);

/** One slice, driven through its registers. The emulated core never runs, so time moves only by wait(). */
class Slice {
  readonly rp: Registers;
  constructor(readonly mcu: RP2040Mcu, readonly index: number) {
    this.rp = registers(mcu);
  }
  at(register: number): number {
    return PWM_BASE + 0x14 * this.index + register;
  }
  /** pwm_init(slice, &config, start): the pico-sdk's writes in the pico-sdk's order. */
  init(csr: number, { div = 1, top = 0xffff, start = false } = {}): this {
    this.rp.writeUint32(this.at(CSR), 0);
    this.rp.writeUint32(this.at(CTR), 0);
    this.rp.writeUint32(this.at(CC), 0);
    this.rp.writeUint32(this.at(TOP), top);
    this.rp.writeUint32(this.at(DIV), Math.round(div * 16));
    this.wait(80);
    this.rp.writeUint32(this.at(CSR), csr | (start ? EN : 0));
    return this;
  }
  /** pwm_set_enabled(): an atomic XOR of the enable bit. */
  enable(on: boolean): void {
    const flip = (this.rp.readUint32(this.at(CSR)) & EN) !== (on ? EN : 0);
    if (flip) this.rp.writeUint32(this.at(CSR) + XOR, EN);
  }
  wait(nanos: number): void {
    tick(this.mcu, nanos);
  }
  get count(): number {
    return this.rp.readUint32(this.at(CTR));
  }
}

function selectFunction(mcu: RP2040Mcu, gpio: number, func: number): void {
  // gpio_set_function(): input on, output not disabled, then the function.
  registers(mcu).writeUint32(PADS_BANK0_BASE + 0x04 + 4 * gpio, 0b01010110);
  registers(mcu).writeUint32(IO_BANK0_BASE + 0x04 + 8 * gpio, func);
}

function pulses(mcu: RP2040Mcu, pin: string, n: number, highNanos = 1000, lowNanos = 1000): void {
  for (let i = 0; i < n; i++) {
    mcu.setInputBit(pin, 1);
    tick(mcu, highNanos);
    mcu.setInputBit(pin, 0);
    tick(mcu, lowNanos);
  }
}

describe("a PWM slice counting edges on its B pin", () => {
  it.each([
    ["rising", RISING, 0, "gp1"],
    ["rising", RISING, 1, "gp19"],
    ["falling", FALLING, 1, "gp3"],
    ["falling", FALLING, 7, "gp15"],
    ["rising", RISING, 4, "gp25"],
  ])("counts %s edges (mode %i, slice %i, %s)", (_name, mode, index, pin) => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, Number(pin.slice(2)), FUNC_PWM);
    const slice = new Slice(mcu, index).init(mode, { start: true });
    pulses(mcu, pin, 7);
    expect(slice.count).toBe(7);
    mcu.setInputBit(pin, 1);
    expect(slice.count).toBe(mode === RISING ? 8 : 7);
    mcu.setInputBit(pin, 0);
    expect(slice.count).toBe(8);
  });

  it("counts one edge however often the same level is fed", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING, { start: true });
    for (let i = 0; i < 20; i++) mcu.setInputBit("gp3", 1);
    expect(slice.count).toBe(1);
  });

  it("counts only while it is enabled", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING);
    pulses(mcu, "gp3", 3);
    expect(slice.count).toBe(0);
    slice.enable(true);
    pulses(mcu, "gp3", 5);
    slice.enable(false);
    pulses(mcu, "gp3", 9);
    expect(slice.count).toBe(5);
    slice.rp.writeUint32(PWM_EN, 1 << 1);
    pulses(mcu, "gp3", 2);
    slice.rp.writeUint32(PWM_EN, 0);
    pulses(mcu, "gp3", 2);
    expect(slice.count).toBe(7);
  });

  it("does not take a pin that is already high for an edge", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    mcu.setInputBit("gp3", 1);
    const slice = new Slice(mcu, 1).init(RISING, { start: true });
    mcu.setInputBit("gp3", 1);
    expect(slice.count).toBe(0);
  });

  it("divides the edges by DIV", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING, { div: 2.5, start: true });
    pulses(mcu, "gp3", 100);
    expect(slice.count).toBe(40);
  });

  it("does not count time, whichever order DIV and CSR are written in", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1);
    slice.rp.writeUint32(slice.at(DIV), 1 << 4);
    slice.wait(1e6);
    slice.rp.writeUint32(slice.at(CSR), RISING | EN);
    slice.wait(1e6);
    expect(slice.count).toBe(0);
    slice.rp.writeUint32(slice.at(DIV), 1 << 4);
    slice.wait(1e6);
    expect(slice.count).toBe(0);
    pulses(mcu, "gp3", 4);
    expect(slice.count).toBe(4);
  });

  it("wraps past TOP and raises the wrap interrupt, so a count can be longer than 16 bits", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING, { top: 9, start: true });
    slice.rp.writeUint32(PWM_INTE, 1 << 1);
    pulses(mcu, "gp3", 9);
    expect([slice.count, slice.rp.readUint32(PWM_INTR)]).toEqual([9, 0]);
    pulses(mcu, "gp3", 1);
    expect([slice.count, slice.rp.readUint32(PWM_INTR)]).toEqual([0, 1 << 1]);
    slice.rp.writeUint32(PWM_INTR, 1 << 1);
    expect(slice.rp.readUint32(PWM_INTR)).toBe(0);
    pulses(mcu, "gp3", 23);
    expect([slice.count, slice.rp.readUint32(PWM_INTR)]).toEqual([3, 1 << 1]);
  });

  it("takes a new TOP at the wrap", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING, { top: 9, start: true });
    slice.rp.writeUint32(slice.at(TOP), 4);
    pulses(mcu, "gp3", 9);
    expect(slice.count).toBe(9);
    pulses(mcu, "gp3", 1 + 5 + 2);
    expect(slice.count).toBe(2);
  });

  it("counts up and back down in phase-correct mode", () => {
    // Datasheet 4.5.2.1 and 4.5.2.3: half the output frequency, so 2 x (TOP + 1) counts, with a "0 to 0 count transition".
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING | PH_CORRECT, { top: 3, start: true });
    const seen: number[] = [];
    for (let i = 0; i < 8; i++) {
      pulses(mcu, "gp3", 1);
      seen.push(slice.count);
    }
    expect(seen).toEqual([1, 2, 3, 3, 2, 1, 0, 0]);
  });

  it("divides a clock down onto its A pin", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    selectFunction(mcu, 2, FUNC_PWM);
    const slice = new Slice(mcu, 1);
    slice.init(RISING, { top: 3 });
    slice.rp.writeUint32(slice.at(CC), 1);
    slice.enable(true);
    const a: string[] = [];
    for (let i = 0; i < 8; i++) {
      pulses(mcu, "gp3", 1);
      a.push(mcu.pinDriveState("gp2"));
    }
    const [L, H] = ["out-low", "out-high"];
    expect(a).toEqual([L, L, L, H, L, L, L, H]);
  });
});

describe("the A output of a PWM slice counting edges", () => {
  const [L, H] = ["out-low", "out-high"];

  it.each([
    ["up", 0, [H, H, L, L, H, H, L, L, H]],
    // Datasheet 4.5.2.1 and 4.5.2.3: 0 1 2 3 3 2 1 0 0.
    ["up and down", PH_CORRECT, [H, H, L, L, L, L, H, H, H]],
  ])("is high while the count is below CC, from the start, counting %s", (_name, mode, levels) => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    selectFunction(mcu, 2, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING | mode, { top: 3 });
    slice.rp.writeUint32(slice.at(CC), 2);
    slice.enable(true);
    const a = [mcu.pinDriveState("gp2")];
    for (let i = 0; i < 8; i++) {
      pulses(mcu, "gp3", 1);
      a.push(mcu.pinDriveState("gp2"));
    }
    expect(a).toEqual(levels);
  });
});

describe("writing DIV while a PWM slice counts its B pin", () => {
  it("leaves a gated count where it is", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 5, FUNC_PWM);
    const slice = new Slice(mcu, 2).init(GATED, { div: 125, start: true });
    mcu.setInputBit("gp5", 1);
    slice.wait(4600);
    slice.rp.writeUint32(slice.at(DIV), 250 << 4);
    expect(slice.count).toBe(4);
    slice.wait(700);
    expect(slice.count).toBe(4);
    slice.wait(200);
    expect(slice.count).toBe(5);
  });

  it("leaves a phase-correct count going down", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING | PH_CORRECT, { top: 4, start: true });
    // Datasheet 4.5.2.1 and 4.5.2.3: 1 2 3 4 4 3 2.
    pulses(mcu, "gp3", 6);
    expect(slice.count).toBe(3);
    slice.rp.writeUint32(slice.at(DIV), 1 << 4);
    pulses(mcu, "gp3", 1);
    expect(slice.count).toBe(2);
  });
});

describe("a PWM slice gated by its B pin", () => {
  it("measures a duty cycle, as the pico-examples' measure_duty_cycle does", () => {
    const mcu = new RP2040Mcu();
    const slice = new Slice(mcu, 2).init(GATED, { div: 100 });
    selectFunction(mcu, 5, FUNC_PWM);
    slice.enable(true);
    pulses(mcu, "gp5", 10, 300_000, 700_000);
    slice.enable(false);
    pulses(mcu, "gp5", 10, 300_000, 700_000);
    expect(slice.count).toBe(3750); // 10 pulses of 300 us at 1.25 MHz
  });

  it("keeps the part of a count each pulse ends on", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 5, FUNC_PWM);
    const slice = new Slice(mcu, 2).init(GATED, { div: 100, start: true });
    // A count is 800 ns, so each pulse is 0.4 of one.
    pulses(mcu, "gp5", 1000, 320, 5000);
    expect(slice.count).toBe(400);
  });

  it("wraps on time when pulses shorter than a count add up to TOP", () => {
    for (const nanos of [100, 300, 400, 700, 1000, 1300]) {
      const mcu = new RP2040Mcu();
      selectFunction(mcu, 5, FUNC_PWM);
      const slice = new Slice(mcu, 2).init(GATED, { div: 125, top: 9, start: true });
      let high = 0;
      for (let i = 0; i < 400; i++) {
        pulses(mcu, "gp5", 1, nanos, 5000);
        high += nanos;
        const wrapped = Math.floor(high / 10_000) > Math.floor((high - nanos) / 10_000);
        expect([nanos, i, slice.count, slice.rp.readUint32(PWM_INTR)]).toEqual([nanos, i, Math.floor(high / 1000) % 10, wrapped ? 1 << 2 : 0]);
        slice.rp.writeUint32(PWM_INTR, 1 << 2);
      }
    }
  });

  it("never reads a count that goes back as the pin falls", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 5, FUNC_PWM);
    const slice = new Slice(mcu, 2).init(GATED, { div: 125, start: true });
    mcu.setInputBit("gp5", 1);
    slice.wait(4600);
    const before = slice.count;
    mcu.setInputBit("gp5", 0);
    expect([before, slice.count]).toEqual([4, 4]);
  });

  it("keeps its direction from pulse to pulse in phase-correct mode", () => {
    // Datasheet 4.5.2.1 and 4.5.2.3: 2 x (TOP + 1) counts, two of them at TOP and two at 0.
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 5, FUNC_PWM);
    const slice = new Slice(mcu, 2).init(GATED | PH_CORRECT, { div: 125, top: 3, start: true });
    const seen: number[] = [];
    for (let i = 0; i < 8; i++) {
      pulses(mcu, "gp5", 1, 1000);
      seen.push(slice.count);
    }
    expect(seen).toEqual([1, 2, 3, 3, 2, 1, 0, 0]);
  });

  it("counts from the moment the pin is given to it, high already", () => {
    const mcu = new RP2040Mcu();
    mcu.setInputBit("gp5", 1);
    const slice = new Slice(mcu, 2).init(GATED, { div: 100, start: true });
    slice.wait(100_000);
    expect(slice.count).toBe(0);
    selectFunction(mcu, 5, FUNC_PWM);
    slice.wait(80_000);
    selectFunction(mcu, 5, FUNC_SIO);
    slice.wait(80_000);
    expect(slice.count).toBe(100);
  });

  it("wraps and interrupts while it runs", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 5, FUNC_PWM);
    const slice = new Slice(mcu, 2).init(GATED, { div: 125, top: 9, start: true });
    slice.wait(50_000);
    expect(slice.rp.readUint32(PWM_INTR)).toBe(0);
    pulses(mcu, "gp5", 1, 13_000);
    expect([slice.count, slice.rp.readUint32(PWM_INTR)]).toEqual([3, 1 << 2]);
  });
});

describe("which pins a PWM slice's B input hears", () => {
  it("does not hear a pin given to another function", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 1, FUNC_SIO);
    selectFunction(mcu, 17, FUNC_PWM);
    mcu.setInputBit("gp1", 1);
    const slice = new Slice(mcu, 0).init(RISING, { start: true });
    pulses(mcu, "gp17", 3);
    pulses(mcu, "gp1", 5);
    expect(slice.count).toBe(3);
    selectFunction(mcu, 17, FUNC_NULL);
    pulses(mcu, "gp17", 3);
    expect(slice.count).toBe(3);
  });

  it("hears both of its pins, or-ed", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 1, FUNC_PWM);
    selectFunction(mcu, 17, FUNC_PWM);
    const slice = new Slice(mcu, 0).init(RISING, { start: true });
    mcu.setInputBit("gp1", 1);
    pulses(mcu, "gp17", 3);
    mcu.setInputBit("gp1", 0);
    pulses(mcu, "gp17", 2);
    expect(slice.count).toBe(3);
  });

  it("does not hear its A pin, or a slice's own free-running output", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 2, FUNC_PWM);
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING, { start: true });
    pulses(mcu, "gp2", 3);
    expect(slice.count).toBe(0);
    slice.init(0, { div: 125, start: true });
    pulses(mcu, "gp3", 5);
    expect(slice.count).toBe(10);
  });
});

describe("a PWM count and the circuit's look-ahead", () => {
  /** Stands in for the engine: before a read, brings gp3 to `level`, as PinSync's feed does. */
  function synced(mcu: RP2040Mcu, level: () => 0 | 1): () => number {
    let reads = 0;
    let feeding = false;
    const sync: StepPinSync = {
      driveChanged: () => {},
      beforePinRead: (pins) => {
        if (!pins.includes("gp3")) return;
        if (feeding) throw new Error("read a pin while it was being fed");
        reads++;
        feeding = true;
        mcu.setInputBit("gp3", level());
        feeding = false;
      },
      beforeAdcSample: () => {},
      stepBegins: () => {},
    };
    mcu.setStepPinSync(sync);
    return () => reads;
  }

  it("brings the pin up to date before the count is read", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(RISING, { start: true });
    let level: 0 | 1 = 0;
    synced(mcu, () => level);
    expect(slice.count).toBe(0);
    level = 1;
    expect(slice.count).toBe(1);
    expect(slice.count).toBe(1);
  });

  it("does not count an edge from before the slice was enabled", () => {
    for (const enable of [(s: Slice) => s.enable(true), (s: Slice) => s.rp.writeUint32(PWM_EN, 1 << 1)]) {
      const mcu = new RP2040Mcu();
      selectFunction(mcu, 3, FUNC_PWM);
      const slice = new Slice(mcu, 1).init(RISING);
      synced(mcu, () => 1);
      enable(slice);
      expect(slice.count).toBe(0);
    }
  });

  it("opens the gate for a level that arrives with the read", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const slice = new Slice(mcu, 1).init(GATED, { div: 125 });
    synced(mcu, () => 1);
    slice.enable(true);
    slice.wait(9000);
    expect(slice.count).toBe(9);
  });

  it("asks nothing of the circuit for a slice that only drives", () => {
    const mcu = new RP2040Mcu();
    selectFunction(mcu, 3, FUNC_PWM);
    const reads = synced(mcu, () => 1);
    const slice = new Slice(mcu, 1).init(0, { start: true });
    void slice.count;
    slice.enable(false);
    expect(reads()).toBe(0);
  });
});

type Part = SimCircuit["components"][number];
const resistor = (id: string, resistance = 1000): Part => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } });

/** Runs a MicroPython program on a Pico wired up by "part.pin part.pin" lines, and returns the numbers it prints. */
function runOnPico(h: number, parts: Part[], wiring: string[], script: string): number[] {
  const wires = wiring.map((line) => {
    const [from, to] = line.split(" ").map((end) => end.split("."));
    return { from_component: from![0]!, from_pin: from![1]!, to_component: to![0]!, to_pin: to![1]! };
  });
  const used = wires.flatMap(({ from_component, from_pin, to_component, to_pin }) => [[from_component, from_pin], [to_component, to_pin]]);
  const pico: Part = {
    id: "pico",
    kind: "raspberry_pi_pico",
    pins: [...new Set(["3v3", "gnd", ...used.filter(([part]) => part === "pico").map(([, pin]) => pin!)])].map((id) => ({ id })),
    params: { vcc: 3.3, usb_power: 1, script: script.replace(/\n/g, "\r\n") },
  };
  const engine = new SimEngine();
  engine.load({ components: [pico, ...parts], wires });
  const mcu = (engine as unknown as { state: { arduinos: Map<string, { _serialOut: string }> } }).state.arduinos.get("pico")!;
  for (let t = 0; t < 0.4; t += h) {
    engine.step(h);
    const printed = /=([\d ]+);/.exec(mcu._serialOut);
    if (printed) return printed[1]!.split(" ").map(Number);
  }
  throw new Error(`no result: ${mcu._serialOut}`);
}

describe("a Pico measuring a signal on its breadboard (real MicroPython)", () => {
  /**
   * GP0 to GP3, slice 1's B pin, through 1 k, and GP2, its A pin, to GP4 the same way. 100 k joins the two.
   * Runs `body` and returns the numbers it prints.
   */
  function measure(h: number, body: string): number[] {
    const script = `
from machine import Pin, PWM, mem32
import time
SLICE = 0x40050000 + 0x14
CTR = SLICE + 8
def start(mode, div):
    Pin(3, Pin.IN)
    mem32[SLICE] = 0
    mem32[SLICE + 4] = div << 4
    mem32[CTR] = 0
    mem32[SLICE + 16] = 0xffff
    mem32[0x40014000 + 4 + 8 * 3] = 4
    mem32[SLICE] = mode << 4 | 1
def stop(mode):
    mem32[SLICE] = mode << 4
    return mem32[CTR]
${body}
`;
    const wiring = ["pico.gp0 r.a", "r.b pico.gp3", "pico.gp2 r2.a", "r2.b pico.gp4", "r3.a pico.gp3", "r3.b pico.gp4"];
    return runOnPico(h, [resistor("r"), resistor("r2"), resistor("r3", 100_000)], wiring, script);
  }

  it.each([
    [1000, 1e-3],
    [1000, 1e-4],
    [6000, 1e-4],
    [20_000, 1e-4],
    [100_000, 1e-4],
    [20_000, 1e-5],
  ])("counts a %i Hz signal of its own for 50 ms, stepping %s s", (hertz, h) => {
    const [count] = measure(h, `
out = PWM(Pin(0)); out.freq(${hertz}); out.duty_u16(32768)
start(2, 1); time.sleep_ms(50); print('=%d;' % stop(2))`);
    // The window is a little over 50 ms: MicroPython takes tens of microseconds to come back from the sleep and stop.
    expect(count! - hertz * 0.05).toBeGreaterThanOrEqual(-1);
    expect(count! - hertz * 0.0502).toBeLessThanOrEqual(1);
  }, 30_000);

  it("measures a 30% duty cycle", () => {
    const [micros] = measure(1e-4, `
out = PWM(Pin(0)); out.freq(1000); out.duty_u16(19661)
start(1, 125); time.sleep_ms(50); print('=%d;' % stop(1))`);
    // 15 ms high in 50, give or take the part of a period the window starts and ends in.
    expect(Math.abs(micros! - 15_000)).toBeLessThan(300);
  }, 30_000);

  it.each([1e-3, 1e-4])("counts every pulse of a burst before it reads, stepping %s s", (h) => {
    const counts = measure(h, `
o = Pin(0, Pin.OUT, value=0)
time.sleep_ms(3)
start(2, 1)
for i in range(50):
    o.value(1); o.value(0)
print('=%d;' % stop(2))`);
    expect(counts).toEqual([50]);
  }, 30_000);

  it.each([1e-3, 1e-4, 1e-5])("reads what its A pin has just done to the circuit, stepping %s s", (h) => {
    // Slice 1 halves the edges onto GP2, wired to GP4: an edge fed to GP3 drives GP2 in the middle of the feed.
    const [wrong] = measure(h, `
o = Pin(0, Pin.OUT, value=0)
time.sleep_ms(3)
back = Pin(4, Pin.IN)
start(2, 1)
mem32[SLICE] = 0
mem32[SLICE + 16] = 1
mem32[SLICE + 12] = 1
mem32[0x40014000 + 4 + 8 * 2] = 4
mem32[SLICE] = 0x21
wrong = 0
for i in range(60):
    o.value(1)
    count = mem32[CTR]
    if back.value() != (count < 1): wrong += 1
    o.value(0)
print('=%d;' % wrong)`);
    expect(wrong).toBe(0);
  }, 30_000);

  it.each([1e-3, 1e-4])("reads an edge it has just made, stepping %s s", (h) => {
    const counts = measure(h, `
o = Pin(0, Pin.OUT, value=0)
time.sleep_ms(3)
start(2, 1)
seen = []
for i in range(4):
    o.value(1); seen.append(mem32[CTR]); o.value(0); seen.append(mem32[CTR])
print('=%s;' % ' '.join(map(str, seen)))`);
    expect(counts).toEqual([1, 1, 2, 2, 3, 3, 4, 4]);
  }, 30_000);
});

describe("a Pico whose slices count what its own pins do to its breadboard (real MicroPython)", () => {
  /** slice(s, top, cc) has slice s count the rising edges on its B pin, and show the count on its A pin if cc is given. */
  const SLICES = `
from machine import Pin, mem32
import time
def slice(s, top, cc=None):
    S = 0x40050000 + 0x14 * s
    Pin(2 * s + 1, Pin.IN)
    mem32[S] = 0x20
    mem32[S + 4] = 1 << 4
    mem32[S + 8] = 0
    mem32[S + 16] = top
    mem32[S + 12] = cc or 0
    mem32[0x40014004 + 8 * (2 * s + 1)] = 4
    if cc is not None: mem32[0x40014004 + 8 * 2 * s] = 4
    mem32[S] = 0x21
def count(s): return mem32[0x40050000 + 0x14 * s + 8]
a = Pin(10, Pin.OUT, value=0)
b = Pin(11, Pin.OUT, value=1)
time.sleep_ms(3)
`;
  const DECODER = "a0,a1,a2,e1n,e2n,e3,y7n,gnd,y6n,y5n,y4n,y3n,y2n,y1n,y0n,vcc".split(",");
  const decoder: Part = { id: "u", kind: "74hc138", pins: DECODER.map((id) => ({ id })), params: {} };
  const decoderWiring = [
    "u.vcc pico.3v3", "u.gnd pico.gnd", "u.e3 pico.3v3", "u.e1n pico.gnd", "u.e2n pico.gnd", "u.a2 pico.gnd",
    "pico.gp10 u.a0", "pico.gp11 u.a1", "u.y0n pico.gp3", "u.y3n pico.gp5", "u.y1n pico.gp7",
  ];

  it.each([1e-3, 1e-4])("moves two pins at once when one write does, stepping %s s", (h) => {
    // The decoder's inputs go from 1 to 2 and back: outputs 0 and 3 would only pulse if one pin moved before the other.
    const counts = runOnPico(h, [decoder], decoderWiring, `${SLICES}
for s in (1, 2, 3): slice(s, 0xffff)
for i in range(100):
    mem32[0xd000001c] = 0xC00
    time.sleep_us(50)
print('=%d %d %d;' % (count(1), count(2), count(3)))
`);
    expect(counts).toEqual([0, 0, 50]);
  }, 30_000);

  it.each([
    ["at the compare level and the wrap", 8, 1e-3],
    ["at the compare level and the wrap", 8, 1e-4],
    ["on the way up and down", 0xa, 1e-4],
  ])("moves a slice's two pins at once when they change on one count, %s (CSR %i), stepping %s s", (_when, csr, h) => {
    // Slice 5's A pin and its inverted B pin swap, and a diode from each holds GP3 high throughout.
    const diode = (id: string): Part => ({ id, kind: "diode", pins: [{ id: "anode" }, { id: "cathode" }], params: {} });
    const wiring = ["pico.gp10 d.anode", "pico.gp11 e.anode", "d.cathode pico.gp3", "e.cathode pico.gp3", "r.a pico.gp3", "r.b pico.gnd", "pico.gp10 q.a", "q.b pico.gp5"];
    const [held, swaps] = runOnPico(h, [diode("d"), diode("e"), resistor("r", 10_000), resistor("q")], wiring, `${SLICES}
S = 0x40050000 + 0x14 * 5
mem32[S] = ${csr}
mem32[S + 4] = 1 << 4
mem32[S + 16] = 12499
mem32[S + 12] = 6250 | 6250 << 16
mem32[0x40014004 + 8 * 10] = 4
mem32[0x40014004 + 8 * 11] = 4
mem32[S] = ${csr} | 1
time.sleep_ms(3)
for s in (1, 2): slice(s, 0xffff)
time.sleep_ms(10)
print('=%d %d;' % (count(1), count(2)))
`);
    expect(held).toBe(0);
    expect(swaps).toBeGreaterThan(40);
  }, 30_000);

  it.each([1e-3, 1e-4])("charges a capacitor from the moment of the write, stepping %s s", (h) => {
    // GP11 charges 20 nF through 5 k, and one write moves it with GP10. The time to read high, with slice 1 on and off.
    const parts = [resistor("r", 1e6), resistor("q", 5000), { id: "c", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 2e-8 } }];
    const wiring = ["pico.gp10 r.a", "r.b pico.gp3", "pico.gp11 q.a", "q.b pico.gp3", "c.a pico.gp3", "c.b pico.gnd"];
    const slowest = [0x20, 0x21].map((csr) => {
      const times = runOnPico(h, parts, wiring, `${SLICES}
b.value(0)
time.sleep_ms(3)
p = Pin(3, Pin.IN)
slice(1, 0xffff)
mem32[0x40050014] = ${csr}
t = []
for i in range(14):
    start = time.ticks_us()
    mem32[0xd0000014] = 0xC00
    while not p.value(): pass
    t.append(time.ticks_diff(time.ticks_us(), start))
    mem32[0xd0000018] = 0xC00
    time.sleep_us(1770)
print('=%d %d;' % (min(t), max(t)))
`);
      expect(times[1]! - times[0]!).toBeLessThan(15);
      return times[1]!;
    });
    expect(Math.abs(slowest[1]! - slowest[0]!)).toBeLessThan(15);
  }, 30_000);

  it.each([
    ["up", 1, 2, 1e-3],
    ["down", 2, 1, 1e-3],
    ["up", 1, 2, 1e-4],
    ["down", 2, 1, 1e-4],
  ])("follows an edge through two slices, numbered %s (%i then %i), before a pin is read, stepping %s s", (_name, first, second, h) => {
    const wiring = [
      "pico.gp10 r.a", `r.b pico.gp${2 * first + 1}`, `pico.gp${2 * first} q.a`, `q.b pico.gp${2 * second + 1}`,
      `pico.gp${2 * second} s.a`, "s.b pico.gp6",
    ];
    // Each divides by two, so the last pin is high for two pulses out of four.
    const levels = runOnPico(h, [resistor("r"), resistor("q"), resistor("s")], wiring, `${SLICES}
end = Pin(6, Pin.IN)
slice(${first}, 1, 1)
slice(${second}, 1, 1)
levels = []
for i in range(12):
    a.value(1)
    levels.append(end.value())
    a.value(0)
print('=%s;' % ' '.join(map(str, levels)))
`);
    expect(levels.slice(4)).toEqual(levels.slice(0, 8));
    expect(levels.slice(0, 4).join("")).toBe("1001");
  }, 30_000);
});
