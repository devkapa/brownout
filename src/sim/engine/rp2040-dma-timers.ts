/**
 * The four pacing timers of the RP2040's DMA, which rp2040js 1.3.3 runs upside down: it waits X/Y clocks between requests,
 * where the datasheet (TIMER0 in the DMA's register list) has them come "at a rate set by ((X/Y) * sys_clk)", one a clock
 * at most. It also reads TIMER3's X from the wrong bits, starts a new period with every channel it starts, and leaves a
 * waiting channel as it is when its timer is set.
 *
 * connectDmaTimers() replaces that on one emulator. A timer runs from when it is set, whether or not a channel listens, so
 * a program that is late to start its next block of samples does not slow the beat down.
 */
import type { RP2040 } from "rp2040js";

const TIMER0 = 0x420;
const TIMERS = 4;
/** The TREQ_SEL value of timer 0; the others follow it. */
const TREQ_TIMER0 = 0x3b;

/** Requests this close to now, in periods, are the one just served: the clock's time carries rounding. */
const REQUEST_ROUNDING = 1e-3;

export function connectDmaTimers(rp2040: RP2040): void {
  const { dma, clock } = rp2040;
  const setAt = new Array<number>(TIMERS).fill(0);

  /** rp2040js asks for the microseconds to wait before a transfer. 0 is no request: a stopped timer, or no timer at all. */
  dma.getTimer = (treq) => {
    const timer = treq - TREQ_TIMER0;
    if (!(timer >= 0 && timer < TIMERS)) return 0;
    const ratio = dma.readUint32(TIMER0 + 4 * timer);
    const x = ratio >>> 16;
    const y = ratio & 0xffff;
    if (x === 0 || y === 0) return 0;
    const period = (1e6 / rp2040.clkSys) * Math.max(1, y / x);
    const elapsed = (clock.nanos - setAt[timer]!) / 1000;
    const served = Math.floor(elapsed / period + REQUEST_ROUNDING);
    return (served + 1) * period - elapsed;
  };

  const writeUint32 = dma.writeUint32.bind(dma);
  dma.writeUint32 = (offset, value) => {
    writeUint32(offset, value);
    const timer = (offset - TIMER0) / 4;
    if (!(timer >= 0 && timer < TIMERS)) return;
    setAt[timer] = clock.nanos;
    for (const channel of dma.channels) {
      if (channel.treq !== TREQ_TIMER0 + timer || !channel.active) continue;
      // Its next request is another one now, or none.
      (channel as unknown as { transferAlarm: { cancel(): void } }).transferAlarm.cancel();
      channel.scheduleTransfer();
    }
  };
}
