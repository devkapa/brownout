/**
 * What a Pico PWM slice puts on its pins, and when it wraps. RP2040 datasheet 4.5.2 and the PWM register list, 4.5.3.
 *
 * In phase-correct mode the count goes up to TOP and back down, at half the output frequency of a slice that wraps
 * (4.5.2.1), so a period is 2 x (TOP + 1) counts: it stands at TOP for two, and at 0 for two. CC and TOP are latched "on
 * the 0 to 0 count transition" (4.5.2.3). A CC of 0 is always low and one above TOP always high (4.5.2.2).
 */
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { beforeEach, describe, expect, it } from "vitest";
import { RP2040Mcu } from "../../../src/sim/engine/rp2040.js";
import { setMcuFirmware, setRp2040Module } from "../../../src/sim/engine/mcu.js";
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
const DMA_BASE = 0x50000000;
const RAM = 0x20000000;
const IO_BANK0_BASE = 0x40014000;
const PADS_BANK0_BASE = 0x4001c000;
const FUNC_PWM = 4;
// The atomic aliases of a register (2.1.2), which the pico-sdk's hw_set_bits() and its kin write.
const XOR = 0x1000;
const SET = 0x2000;
const CLR = 0x3000;

const EN = 1;
const PH_CORRECT = 1 << 1;
const A_INV = 1 << 2;
const B_INV = 1 << 3;
const RISING = 2 << 4;

interface Registers {
  readUint32(address: number): number;
  writeUint32(address: number, value: number): void;
  readonly pwm: { channelInterrupt(index: number): void };
}

/** Slice 1 (A on GP2, B on GP3) counting once a microsecond, driven through its registers with the core stopped. */
class Slice {
  readonly mcu = new RP2040Mcu();
  readonly rp = (this.mcu as unknown as { rp2040: Registers }).rp2040;
  /** The clock's time at each wrap. */
  readonly wraps: number[] = [];
  private readonly clock = (this.mcu as unknown as { sim: { clock: { nanos: number; tick(nanos: number): void } } }).sim.clock;

  constructor() {
    for (const gpio of [2, 3]) {
      this.rp.writeUint32(PADS_BANK0_BASE + 0x04 + 4 * gpio, 0b01010110); // gpio_set_function(): the input buffer on
      this.rp.writeUint32(IO_BANK0_BASE + 0x04 + 8 * gpio, FUNC_PWM);
    }
    const { pwm } = this.rp;
    const interrupt = pwm.channelInterrupt.bind(pwm);
    pwm.channelInterrupt = (index) => {
      this.wraps.push(this.clock.nanos);
      // A clock that never gets past a wrap would hang the test run too.
      if (this.wraps.length > 1000) throw new Error("the slice wraps without end");
      interrupt(index);
    };
  }
  write(register: number, value: number): void {
    this.rp.writeUint32(PWM_BASE + 0x14 + register, value);
  }
  read(register: number): number {
    return this.rp.readUint32(PWM_BASE + 0x14 + register);
  }
  start(csr: number, { top = 0xffff, a = 0, b = 0, div = 125 } = {}): this {
    this.write(TOP, top);
    this.write(CC, (b << 16) | a);
    this.write(DIV, div << 4);
    this.write(CSR, csr | EN);
    return this;
  }
  wait(nanos: number): void {
    this.clock.tick(nanos);
  }
  get pins(): string {
    return ["gp2", "gp3"].map((pin) => (this.mcu.pinDriveState(pin) === "out-high" ? "H" : "L")).join("");
  }
  /** [count, pins] during each of the next `n` counts. */
  sample(n: number): Array<[number, string]> {
    const seen: Array<[number, string]> = [];
    for (let i = 0; i < n; i++) {
      this.wait(400);
      seen.push([this.read(CTR), this.pins]);
      this.wait(600);
    }
    return seen;
  }
}

/** The counts of one period, from the datasheet. */
const period = (mode: number, top: number): number[] => {
  const up = Array.from({ length: top + 1 }, (_, i) => i);
  return mode & PH_CORRECT ? [...up, ...up.slice().reverse()] : up;
};
const level = (count: number, cc: number) => (count < cc ? "H" : "L");

let slice: Slice;
beforeEach(() => {
  slice = new Slice();
});

describe.each([["wrapping", 0], ["phase-correct", PH_CORRECT]])("a %s PWM slice", (_name, mode) => {
  it.each([
    [0, 0, 1],
    [1, 1, 2],
    [3, 2, 0],
    [3, 1, 4],
    [4, 4, 5],
    [4, 3, 9],
  ])("is high while its count is below CC, from the start (TOP %i, CC %i and %i)", (top, a, b) => {
    slice.start(mode, { top, a, b });
    const counts = [...period(mode, top), ...period(mode, top), ...period(mode, top)];
    expect(slice.sample(counts.length)).toEqual(counts.map((count) => [count, level(count, a) + level(count, b)]));
  });

  it.each([0, 1, 2, 7])("wraps once a period, at the end of it (TOP %i)", (top) => {
    slice.start(mode, { top, a: 1 });
    const length = 1000 * period(mode, top).length;
    slice.wait(length - 1);
    expect(slice.wraps).toEqual([]);
    slice.wait(1 + 3 * length);
    expect(slice.wraps).toEqual([1, 2, 3, 4].map((n) => n * length));
    expect(slice.read(CTR)).toBe(0);
  });

  it("takes a new CC and TOP at the wrap", () => {
    slice.start(mode, { top: 3, a: 2, b: 1 });
    slice.sample(1);
    slice.write(TOP, 2);
    slice.write(CC, (3 << 16) | 1);
    const rest = period(mode, 3).slice(1);
    expect(slice.sample(rest.length)).toEqual(rest.map((count) => [count, level(count, 2) + level(count, 1)]));
    const next = [...period(mode, 2), ...period(mode, 2)];
    expect(slice.sample(next.length)).toEqual(next.map((count) => [count, level(count, 1) + level(count, 3)]));
  });

  it("inverts its outputs", () => {
    slice.start(mode | A_INV, { top: 3, a: 2, b: 2 });
    expect(slice.sample(4).map(([, pins]) => pins)).toEqual(["LH", "LH", "HL", "HL"]);
    slice.write(CTR, 0);
    slice.write(CSR, mode | B_INV | EN);
    expect(slice.sample(4).map(([, pins]) => pins)).toEqual(["HL", "HL", "LH", "LH"]);
  });

  it("holds its pins and its count while it is off, and goes on from there", () => {
    const counts = period(mode, 3);
    for (const [i, count] of counts.entries()) {
      slice = new Slice().start(mode, { top: 3, a: 2, b: 3 });
      slice.sample(i);
      const held = [count, level(count, 2) + level(count, 3)];
      slice.write(CSR + CLR, EN);
      slice.write(CC, 0);
      expect([slice.read(CTR), slice.pins]).toEqual(held);
      slice.wait(20_000);
      expect([slice.read(CTR), slice.pins]).toEqual(held);
      slice.write(CSR + SET, EN);
      const rest = counts.slice(i);
      expect(slice.sample(rest.length)).toEqual(rest.map((next) => [next, "LL"]));
      expect(slice.wraps).toHaveLength(1);
    }
  });

  it("reads the count it is on until the next one is due", () => {
    slice.start(mode, { top: 9 });
    slice.wait(3999);
    expect(slice.read(CTR)).toBe(3);
    slice.write(CSR, mode);
    expect(slice.read(CTR)).toBe(3);
  });

  it("has its pins follow a count that is written", () => {
    slice.start(mode, { top: 9, a: 5, b: 1 });
    slice.write(CTR, 7);
    expect(slice.pins).toBe("LL");
    slice.write(CTR, 3);
    expect(slice.sample(3)).toEqual([[3, "HL"], [4, "HL"], [5, "LL"]]);
  });

  it("does not miss a compare or a wrap when DIV is written just before it", () => {
    slice.start(mode, { top: 3, a: 2, b: 4 });
    slice.wait(1900);
    slice.write(DIV, 125 << 4);
    slice.wait(200);
    expect([slice.read(CTR), slice.pins]).toEqual([2, "LH"]);
    slice.wait(1000 * period(mode, 3).length - 2200);
    expect(slice.wraps).toHaveLength(0);
    slice.write(DIV, 125 << 4);
    slice.wait(200);
    expect([slice.read(CTR), slice.pins, slice.wraps.length]).toEqual([0, "HH", 1]);
  });
});

describe("changing a running PWM slice between modes", () => {
  it("wraps from TOP to 0 once phase-correct mode is off, as MicroPython counts on to stop a slice", () => {
    slice.start(PH_CORRECT, { top: 3, a: 2 });
    slice.sample(5);
    slice.write(CC, 0);
    slice.write(CSR + CLR, PH_CORRECT);
    slice.write(CTR, 3);
    expect(slice.sample(2)).toEqual([[3, "LL"], [0, "LL"]]);
    expect(slice.wraps).toHaveLength(1);
  });

  it("turns at TOP once phase-correct mode is on", () => {
    slice.start(0, { top: 3, a: 2 });
    slice.sample(2);
    slice.write(CSR + SET, PH_CORRECT);
    expect(slice.sample(7).map(([count]) => count)).toEqual([2, 3, 3, 2, 1, 0, 0]);
  });
});

it("a PWM slice keeps the part of a count it is into when it changes mode", () => {
  for (const [from, to] of [[0, PH_CORRECT], [PH_CORRECT, 0]] as const) {
    slice = new Slice().start(from, { top: 9 });
    slice.wait(2900);
    slice.write(CSR, to | EN);
    expect(slice.read(CTR)).toBe(2);
    slice.wait(200);
    expect(slice.read(CTR)).toBe(3);
  }
});

it("a gated PWM slice wraps when its gate closes on the very count it is due", () => {
  // Slice 1 divides slice 0's 10 us clock by ten, and its A output gates slice 2 through a wire: 50 us open, 50 us shut.
  const at = (index: number, register: number, value: number) => slice.rp.writeUint32(PWM_BASE + 0x14 * index + register, value);
  const wire = { gp0: "gp3", gp2: "gp5" };
  for (const gpio of [0, 5]) {
    slice.rp.writeUint32(PADS_BANK0_BASE + 0x04 + 4 * gpio, 0b01010110);
    slice.rp.writeUint32(IO_BANK0_BASE + 0x04 + 8 * gpio, FUNC_PWM);
  }
  slice.mcu.setStepPinSync({
    driveChanged: (pin, state) => {
      const to = wire[pin as keyof typeof wire];
      if (to) slice.mcu.setInputBit(to, state === "out-high" ? 1 : 0);
    },
    beforePinRead: () => {},
    beforeAdcSample: () => {},
    stepBegins: () => {},
  });
  const wraps = [0, 0, 0];
  const { pwm } = slice.rp;
  pwm.channelInterrupt = (index) => void wraps[index]!++;
  for (const [index, csr, top, cc, div] of [[2, 1 << 4, 9, 5, 125], [1, RISING, 9, 5, 1], [0, 0, 9, 5, 125]] as const) {
    at(index, TOP, top);
    at(index, CC, cc);
    at(index, DIV, div << 4);
    at(index, CSR, csr | EN);
  }
  slice.wait(1_000_500);
  expect(wraps).toEqual([100, 10, 50]);
});

describe("a phase-correct PWM slice that is not running freely", () => {
  it("does not wrap on the edge it makes on its own B pin as it starts", () => {
    slice.mcu.setStepPinSync({
      driveChanged: (pin, state) => {
        if (pin === "gp2") slice.mcu.setInputBit("gp3", state === "out-high" ? 1 : 0);
      },
      beforePinRead: () => {},
      beforeAdcSample: () => {},
      stepBegins: () => {},
    });
    slice.start(PH_CORRECT | RISING, { top: 0, a: 1, div: 1 });
    expect([slice.pins[0], slice.wraps.length]).toEqual(["H", 0]);
  });

  it("reads back a count above TOP while it is off, as the pico-sdk's hardware_pwm_test expects", () => {
    slice.start(PH_CORRECT, { top: 100 });
    slice.write(CSR, PH_CORRECT);
    for (const count of [1234, 150, 60]) {
      slice.write(CTR, count);
      slice.write(DIV, 100 << 4);
      expect(slice.read(CTR)).toBe(count);
    }
  });

  it.each([0, 2])("wraps on the last edge of a period when it counts edges (TOP %i)", (top) => {
    slice.start(PH_CORRECT | RISING, { top, a: 1, div: 1 });
    const counts = [...period(PH_CORRECT, top), ...period(PH_CORRECT, top)];
    for (const [i, count] of counts.entries()) {
      expect([slice.read(CTR), slice.pins[0], slice.wraps.length]).toEqual([count, level(count, 1), i < counts.length / 2 ? 0 : 1]);
      slice.mcu.setInputBit("gp3", 1);
      slice.mcu.setInputBit("gp3", 0);
    }
    expect(slice.wraps).toHaveLength(2);
  });
});

describe("the PWM's EN register", () => {
  it("reads the enable bit of every slice", () => {
    slice.rp.writeUint32(PWM_EN, 0xa5);
    expect(slice.rp.readUint32(PWM_EN)).toBe(0xa5);
    slice.write(CSR, EN);
    expect(slice.rp.readUint32(PWM_EN)).toBe(0xa7);
  });

  it("starts, stops and flips some slices without touching the others", () => {
    slice.start(0, { top: 3, a: 2 });
    slice.rp.writeUint32(PWM_EN + SET, 1 << 6);
    expect(slice.rp.readUint32(PWM_EN)).toBe(0b0100_0010);
    expect(slice.sample(4).map(([count]) => count)).toEqual([0, 1, 2, 3]);
    slice.rp.writeUint32(PWM_EN + CLR, 1 << 6);
    slice.rp.writeUint32(PWM_EN + XOR, 1 << 4);
    expect(slice.rp.readUint32(PWM_EN)).toBe(0b0001_0010);
    expect(slice.sample(4).map(([count]) => count)).toEqual([0, 1, 2, 3]);
  });
});

// "The same pulse which sets the interrupt flag in INTR is also available as a one-cycle data request to the RP2040 system
// DMA. For each cycle the DMA sees a DREQ asserted, it will make one data transfer", so "one transfer per counter period"
// (4.5.2.7). This is how a Pico plays sampled audio.
describe.each([["wrapping", 0], ["phase-correct", PH_CORRECT]])("DMA paced by the wraps of a %s PWM slice", (_name, mode) => {
  const SAMPLES = [1, 3, 0, 2];
  const length = period(mode, 3).length;
  /** Has a DMA channel write `count` of the samples to slice 1's CC, one a wrap, and then start `chainTo`. */
  const play = (channel: number, { first = 0, count = 4, chainTo = channel, trigger = true } = {}) => {
    SAMPLES.forEach((cc, i) => slice.rp.writeUint32(RAM + 4 * i, cc));
    const at = DMA_BASE + 0x40 * channel;
    slice.rp.writeUint32(at + 0x00, RAM + 4 * first);
    slice.rp.writeUint32(at + 0x04, PWM_BASE + 0x14 + CC);
    slice.rp.writeUint32(at + 0x08, count);
    // TREQ_SEL is slice 1's wrap (25); INCR_READ, 32 bits a transfer, EN. CTRL_TRIG starts the channel, AL1_CTRL does not.
    slice.rp.writeUint32(at + (trigger ? 0x0c : 0x10), (25 << 15) | (chainTo << 11) | (1 << 4) | (2 << 2) | 1);
  };
  const remaining = (channel: number) => slice.rp.readUint32(DMA_BASE + 0x40 * channel + 0x08);
  /** How many counts GP2 is high for in each of the next `n` periods. */
  const highs = (n: number) =>
    Array.from({ length: n }, () => slice.sample(length).filter(([, pins]) => pins[0] === "H").length / (mode ? 2 : 1));

  it("plays each sample for one period", () => {
    play(0);
    slice.start(mode, { top: 3, a: 4 });
    // A sample is written just after a wrap, so it is latched at the next.
    expect(highs(7)).toEqual([4, 4, ...SAMPLES, 2]);
  });

  it("makes one transfer at each wrap and none between", () => {
    play(0);
    slice.start(mode, { top: 3 });
    const left = Array.from({ length: 5 * length }, () => {
      slice.wait(1000);
      return remaining(0);
    });
    expect(left).toEqual(left.map((_, i) => Math.max(0, 4 - Math.floor((i + 1) / length))));
  });

  it("waits for the next wrap when it starts between two", () => {
    slice.start(mode, { top: 3 });
    slice.wait(1000 * (3 * length + 1));
    play(0);
    slice.wait(1000 * (length - 1) - 1);
    expect(remaining(0)).toBe(4);
    slice.wait(2);
    expect(remaining(0)).toBe(3);
  });

  it("keeps the rate from one channel to the one it is chained to", () => {
    play(1, { first: 2, count: 2, trigger: false });
    play(0, { count: 2, chainTo: 1 });
    slice.start(mode, { top: 3, a: 4 });
    expect(highs(7)).toEqual([4, 4, ...SAMPLES, 2]);
  });
});

describe("a MicroPython program", () => {
  /** Runs `code`, with GP2 loaded by a resistor to ground, and returns the numbers it prints between = and ;. */
  function run(code: string): number[] {
    const script = `
from machine import Pin, mem32
import time
Pin(2, Pin.OUT)
mem32[0x40014000 + 4 + 8 * 2] = 4
S = 0x40050014
def start(csr, div, top, cc):
    mem32[S] = 0
    mem32[S + 8] = 0
    mem32[S + 4] = div << 4
    mem32[S + 16] = top
    mem32[S + 12] = cc
    mem32[S] = csr | 1
${code}
`;
    const circuit: SimCircuit = {
      components: [
        {
          id: "pico",
          kind: "raspberry_pi_pico",
          pins: ["gp2", "3v3", "gnd"].map((id) => ({ id })),
          params: { vcc: 3.3, usb_power: 1, script: script.replace(/\n/g, "\r\n") },
        },
        { id: "r", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } },
      ],
      wires: [
        { from_component: "pico", from_pin: "gp2", to_component: "r", to_pin: "a" },
        { from_component: "r", from_pin: "b", to_component: "pico", to_pin: "gnd" },
      ],
    };
    const engine = new SimEngine();
    engine.load(circuit);
    const mcu = (engine as unknown as { state: { arduinos: Map<string, { _serialOut: string }> } }).state.arduinos.get("pico")!;
    for (let t = 0; t < 0.4; t += 1e-4) {
      engine.step(1e-4);
      const printed = /=([\d ]+);/.exec(mcu._serialOut);
      if (printed) return printed[1]!.split(" ").map(Number);
    }
    throw new Error(`no result: ${mcu._serialOut}`);
  }

  // Without the fix this one never returns: the clock stops at the first wrap.
  it("goes on running with a phase-correct slice whose TOP is 0", () => {
    expect(run("start(2, 255, 0, 1)\ntime.sleep_ms(1)\nprint('=%d;' % mem32[0x40050000 + 0xa4])")).toEqual([2]);
  }, 30_000);

  it("plays samples by DMA, one a wrap", () => {
    // A wrap every 100 us. The DMA has 20 samples to write, so it is busy for 20 wraps, less the part of one before it starts.
    const [micros, last] = run(`import rp2, array
samples = array.array('I', range(1, 21))
start(0, 125, 99, 0)
dma = rp2.DMA()
t = time.ticks_us()
dma.config(read=samples, write=S + 12, count=20, ctrl=dma.pack_ctrl(inc_write=False, treq_sel=25), trigger=True)
while dma.active():
    pass
t = time.ticks_diff(time.ticks_us(), t)
print('=%d %d;' % (t, mem32[S + 12]))`);
    expect(last).toBe(20);
    expect(micros).toBeGreaterThan(1900);
    expect(micros).toBeLessThan(2150);
  }, 30_000);

  it("sleeps on while DMA stamps the edges its slice counts", () => {
    // Each rising edge on GP3 wraps slice 1, whose request copies the microsecond timer. The edges come between steps.
    const mcu = new RP2040Mcu(
      new Uint8Array(readFileSync(fileURLToPath(new URL("../../fixtures/firmware/pico-micropython.uf2", import.meta.url)))),
    );
    mcu.runScript(
      `
from machine import Pin, mem32
import rp2, array, time
Pin(3, Pin.IN)
mem32[0x40014000 + 4 + 8 * 3] = 4
stamps = array.array('I', [0] * 5)
mem32[0x40050014 + 4] = 1 << 4
mem32[0x40050014 + 16] = 0
mem32[0x40050014] = 2 << 4 | 1
dma = rp2.DMA()
dma.config(read=0x40054028, write=stamps, count=5, ctrl=dma.pack_ctrl(inc_read=False, treq_sel=25), trigger=True)
time.sleep_ms(20)
print('=%d %d %d %d;' % tuple(stamps[i + 1] - stamps[i] for i in range(4)))
`.replace(/\n/g, "\r\n"),
    );
    let printed: RegExpExecArray | null = null;
    for (let i = 0; i < 400 && !printed; i++) {
      mcu.setInputBit("gp3", i & 1 ? 1 : 0);
      mcu.step(1e-3);
      printed = /=([\d ]+);/.exec((mcu as unknown as { _serialOut: string })._serialOut);
    }
    const gaps = printed?.[1]!.split(" ").map(Number) ?? [];
    expect(gaps).toHaveLength(4);
    for (const gap of gaps) expect(Math.abs(gap - 2000)).toBeLessThan(5);
  }, 30_000);

  it("reads the duty of its phase-correct output back from the pin", () => {
    // 100 counts of 1 us up and as many down, high for 30 of each.
    const [high] = run(`start(2, 125, 99, 30)
high = 0
for i in range(1000):
    high += mem32[0xd0000004] >> 2 & 1
print('=%d;' % high)`);
    expect(Math.abs(high! - 300)).toBeLessThan(30);
  }, 30_000);
});
