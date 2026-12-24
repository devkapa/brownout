/**
 * The RP2040 DMA's four pacing timers, which give a program a sample rate without using a PWM slice for it. From the
 * description of their registers in the datasheet (TIMER0): "The pacing timer produces TREQ assertions at a rate set by
 * ((X/Y) * sys_clk). This equation is evaluated every sys_clk cycles and therefore can only generate TREQs at a rate of 1
 * per sys_clk (i.e. permanent TREQ) or less." X is the upper half of the register and Y the lower.
 */
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { beforeEach, describe, expect, it } from "vitest";
import { RP2040Mcu } from "../../../src/sim/engine/rp2040.js";

const DMA_BASE = 0x50000000;
const TIMER0 = DMA_BASE + 0x420;
const CHAN_ABORT = DMA_BASE + 0x444;
const RAM = 0x20000000;
const TREQ_TIMER0 = 0x3b;
/** One period of the 125 MHz system clock. */
const CLOCK_NANOS = 8;
const TIMERS = [0, 1, 2, 3];

interface Registers {
  readUint32(address: number): number;
  writeUint32(address: number, value: number): void;
}

let rp: Registers;
let clock: { nanos: number; tick(nanos: number): void };
beforeEach(() => {
  const mcu = new RP2040Mcu();
  rp = (mcu as unknown as { rp2040: Registers }).rp2040;
  clock = (mcu as unknown as { sim: { clock: typeof clock } }).sim.clock;
});

const setTimer = (timer: number, x: number, y: number) => rp.writeUint32(TIMER0 + 4 * timer, ((x << 16) | y) >>> 0);
/** Has channel 0 make `count` transfers at the pace of a timer. */
const start = (timer: number, count: number) => {
  rp.writeUint32(DMA_BASE + 0x00, RAM);
  rp.writeUint32(DMA_BASE + 0x04, RAM + 0x100);
  rp.writeUint32(DMA_BASE + 0x08, count);
  rp.writeUint32(DMA_BASE + 0x0c, ((TREQ_TIMER0 + timer) << 15) | (2 << 2) | 1);
};
const remaining = () => rp.readUint32(DMA_BASE + 0x08);
const waitClocks = (clocks: number) => clock.tick(clocks * CLOCK_NANOS);
/** The transfers left after each of the next `n` waits. */
const sample = (n: number, clocks: number) =>
  Array.from({ length: n }, () => {
    waitClocks(clocks);
    return remaining();
  });

describe.each(TIMERS)("DMA pacing timer %i", (timer) => {
  it("makes X requests every Y clocks", () => {
    setTimer(timer, 1, 12500);
    start(timer, 4);
    waitClocks(12499);
    expect(remaining()).toBe(4);
    waitClocks(2);
    expect(remaining()).toBe(3);
    expect(sample(4, 12500)).toEqual([2, 1, 0, 0]);
  });

  it("keeps the average rate when a period is not a whole number of clocks", () => {
    setTimer(timer, 3, 1000);
    start(timer, 5000);
    // 333 1/3 clocks each: three requests every 1000 clocks, with no drift.
    waitClocks(1);
    expect(sample(1000, 1000)).toEqual(Array.from({ length: 1000 }, (_, i) => 5000 - 3 * (i + 1)));
  });

  it("makes no request while X is 0", () => {
    setTimer(timer, 0, 1);
    start(timer, 4);
    expect(sample(3, 100_000)).toEqual([4, 4, 4]);
  });
});

describe("a DMA pacing timer", () => {
  it.each([[1, 1], [0xffff, 0xffff], [5, 2]])("makes at most one request a clock (X %i, Y %i)", (x, y) => {
    setTimer(0, x, y);
    start(0, 4);
    waitClocks(0.5);
    expect(sample(5, 1)).toEqual([3, 2, 1, 0, 0]);
  });

  it("runs on its own from when it is set, so a channel that is started late joins its beat", () => {
    waitClocks(137);
    setTimer(0, 1, 1000);
    waitClocks(5700);
    start(0, 4);
    waitClocks(299);
    expect(remaining()).toBe(4);
    waitClocks(2);
    expect(remaining()).toBe(3);
  });

  it.each([1000, 12500, 65535])("serves a channel that is started, or set up again, a clock before a request (Y %i)", (y) => {
    setTimer(0, 1, y);
    waitClocks(y - 1);
    start(0, 4);
    waitClocks(2);
    expect(remaining()).toBe(3);
    waitClocks(y - 2);
    rp.writeUint32(DMA_BASE + 0x10, rp.readUint32(DMA_BASE + 0x10));
    waitClocks(2);
    expect(remaining()).toBe(2);
  });

  it.each([
    ["the timer", () => setTimer(0, 11, 997)],
    ["the channel", () => rp.writeUint32(DMA_BASE + 0x10, rp.readUint32(DMA_BASE + 0x10))],
  ])("loses no request to a write to %s in the very clock it is due", (_name, write) => {
    setTimer(0, 11, 997);
    start(0, 1000);
    // The 55th request is due now, but 90 7/11 clocks added up 55 times come a rounding error later.
    for (let i = 0; i < 5 * 997; i++) waitClocks(1);
    write();
    waitClocks(0.5);
    expect(remaining()).toBe(1000 - 55);
  });

  it("keeps its beat when it is set again, to the same rate or another", () => {
    setTimer(0, 1, 1000);
    start(0, 100);
    waitClocks(1);
    for (let i = 0; i < 10; i++) {
      waitClocks(900);
      setTimer(0, 1, 1000);
    }
    expect(remaining()).toBe(91);
    // A tenth of a period in from here, where the last of those writes left it at 9000.
    setTimer(0, 1, 2000);
    waitClocks(1997);
    expect(remaining()).toBe(91);
    waitClocks(3);
    expect(remaining()).toBe(90);
  });

  it("makes no transfer too many for a channel that sets its own rate", () => {
    // Four rates, written by the channel they pace.
    [100, 200, 300, 400].forEach((y, i) => rp.writeUint32(RAM + 4 * i, (1 << 16) | y));
    rp.writeUint32(RAM + 16, (1 << 16) | 500);
    setTimer(0, 1, 50);
    rp.writeUint32(DMA_BASE + 0x00, RAM);
    rp.writeUint32(DMA_BASE + 0x04, TIMER0);
    rp.writeUint32(DMA_BASE + 0x08, 4);
    rp.writeUint32(DMA_BASE + 0x0c, (TREQ_TIMER0 << 15) | (1 << 4) | (2 << 2) | 1);
    const at: number[] = [];
    for (let clocks = 1, left = 4; clocks <= 2000; clocks++) {
      waitClocks(1);
      if (remaining() !== left) at.push(clocks);
      left = remaining();
    }
    expect(at).toEqual([50, 150, 350, 650]);
    expect(remaining()).toBe(0);
    expect(rp.readUint32(TIMER0)).toBe((1 << 16) | 400);
  });

  it("leaves alone what a program writes in the clock of a transfer to another register", () => {
    const INTR = DMA_BASE + 0x400;
    const INTS0 = DMA_BASE + 0x40c;
    const acknowledged: number[] = [];
    for (const y of [3, 5, 7, 11, 101, 997]) {
      setTimer(0, 0, 0);
      // Channel 3 is done at once and raises its interrupt.
      [RAM, RAM + 0x100, 1, (0x3f << 15) | (3 << 11) | (2 << 2) | 1].forEach((value, i) => rp.writeUint32(DMA_BASE + 0xc0 + 4 * i, value));
      waitClocks(4);
      expect(rp.readUint32(INTR)).toBe(8);
      // Channel 0 writes channel 5's READ_ADDR. Its fourth transfer is a rounding error away as the program acknowledges.
      setTimer(0, 3, y);
      [RAM, DMA_BASE + 0x140, 1000, (TREQ_TIMER0 << 15) | (2 << 2) | 1].forEach((value, i) => rp.writeUint32(DMA_BASE + 4 * i, value));
      const due = 4 * Math.max(1, y / 3) * CLOCK_NANOS;
      clock.tick(due - 0.01);
      rp.writeUint32(INTS0, 8);
      acknowledged.push(rp.readUint32(INTR) & 8);
      expect(remaining()).toBe(996);
      rp.writeUint32(CHAN_ABORT, 1);
    }
    expect(acknowledged).toEqual([0, 0, 0, 0, 0, 0]);
  });

  it("keeps the rate of a program that takes a while to start each block", () => {
    setTimer(0, 1, 1000);
    for (let block = 0; block < 10; block++) {
      waitClocks(150);
      start(0, 2);
      waitClocks(1850);
      expect(remaining()).toBe(0);
    }
  });

  it("serves a channel that was started before the timer was", () => {
    start(0, 4);
    waitClocks(1000);
    setTimer(0, 1, 100);
    waitClocks(1);
    expect(sample(5, 100)).toEqual([3, 2, 1, 0, 0]);
  });

  it("changes pace, and stops, under a channel that is waiting for it", () => {
    setTimer(0, 1, 60_000);
    start(0, 6);
    setTimer(0, 1, 100);
    waitClocks(1);
    expect(sample(2, 100)).toEqual([5, 4]);
    setTimer(0, 0, 100);
    expect(sample(2, 60_000)).toEqual([4, 4]);
  });

  it("leaves alone a channel that was stopped, and one that another timer paces", () => {
    setTimer(1, 1, 1000);
    start(1, 4);
    waitClocks(500);
    setTimer(0, 1, 10);
    waitClocks(499);
    expect(remaining()).toBe(4);
    waitClocks(2);
    expect(remaining()).toBe(3);
    rp.writeUint32(CHAN_ABORT, 1);
    setTimer(1, 1, 10);
    waitClocks(1000);
    expect(remaining()).toBe(3);
  });
});

it("a MicroPython program sends samples at the pace of a DMA timer", () => {
  const firmware = new Uint8Array(readFileSync(fileURLToPath(new URL("../../fixtures/firmware/pico-micropython.uf2", import.meta.url))));
  const mcu = new RP2040Mcu(firmware);
  // 20 samples at 125 MHz / 12500 = 10 kHz: 1.9 to 2 ms, from where the timer is as the channel starts.
  mcu.runScript(
    `
import rp2, array, time
from machine import mem32
mem32[0x50000420] = 1 << 16 | 12500
samples = array.array('I', range(1, 21))
out = array.array('I', [0])
dma = rp2.DMA()
t = time.ticks_us()
dma.config(read=samples, write=out, count=20, ctrl=dma.pack_ctrl(inc_write=False, treq_sel=0x3b), trigger=True)
while dma.active():
    pass
t = time.ticks_diff(time.ticks_us(), t)
print('=%d %d;' % (t, out[0]))
`.replace(/\n/g, "\r\n"),
  );
  let printed: RegExpExecArray | null = null;
  for (let t = 0; t < 0.4 && !printed; t += 1e-4) {
    mcu.step(1e-4);
    printed = /=(\d+) (\d+);/.exec((mcu as unknown as { _serialOut: string })._serialOut);
  }
  expect(Number(printed?.[2])).toBe(20);
  expect(Number(printed?.[1])).toBeGreaterThan(1850);
  expect(Number(printed?.[1])).toBeLessThan(2150);
}, 30_000);
