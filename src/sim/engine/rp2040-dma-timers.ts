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

/** A request this many clocks away is the one just served: the clock's time carries rounding. */
const REQUEST_ROUNDING = 0.01;

/** What rp2040js declares protected: the value as the program wrote it, which the registers it clears bits with read. */
interface WrittenValue {
  rawWriteValue: number;
}

export function connectDmaTimers(rp2040: RP2040): void {
  const { dma, clock } = rp2040;
  /** When each timer's beat began. */
  const beganAt = new Array<number>(TIMERS).fill(0);

  const isTimer = (timer: number) => timer >= 0 && timer < TIMERS;
  const clockNanos = () => 1e9 / rp2040.clkSys;
  /** Nanoseconds between a timer's requests, or 0 if it makes none. */
  const periodOf = (timer: number) => {
    const ratio = dma.readUint32(TIMER0 + 4 * timer);
    const x = ratio >>> 16;
    const y = ratio & 0xffff;
    return x === 0 || y === 0 ? 0 : clockNanos() * Math.max(1, y / x);
  };
  /** Nanoseconds since a timer's last request, given its period. Just before a request that is due now, a little below 0. */
  const sinceRequest = (timer: number, period: number) => {
    const elapsed = clock.nanos - beganAt[timer]!;
    return elapsed - period * Math.floor((elapsed + REQUEST_ROUNDING * clockNanos()) / period);
  };

  /** rp2040js asks for the microseconds to wait before a transfer. 0 is no request: a stopped timer, or no timer at all. */
  dma.getTimer = (treq) => {
    const timer = treq - TREQ_TIMER0;
    const period = isTimer(timer) ? periodOf(timer) : 0;
    return period && (period - sinceRequest(timer, period)) / 1000;
  };

  const alarmOf = (channel: (typeof dma.channels)[number]) =>
    (channel as unknown as { transferAlarm: { nanos: number; scheduled: boolean; callback: () => void; cancel(): void } }).transferAlarm;
  for (const channel of dma.channels) {
    const alarm = alarmOf(channel);
    alarm.callback = () => {
      alarm.scheduled = false; // rp2040js leaves it set
      channel.transfer();
      // The last transfer can be to the channel's own timer or control register, and that schedules it again.
      if (!channel.active) alarm.cancel();
    };
  }
  /** Makes the transfers that are due now but for rounding: the write to come would put them off by a period. */
  const settleTransfers = () => {
    // A transfer can write a register of the DMA itself, and the write to come is to find its own value here.
    const written = dma as unknown as WrittenValue;
    const { rawWriteValue } = written;
    for (const channel of dma.channels) {
      const alarm = alarmOf(channel);
      if (!alarm.scheduled || !isTimer(channel.treq - TREQ_TIMER0)) continue;
      if (alarm.nanos - clock.nanos >= REQUEST_ROUNDING * clockNanos()) continue;
      alarm.cancel();
      alarm.callback();
    }
    written.rawWriteValue = rawWriteValue;
  };

  const writeUint32 = dma.writeUint32.bind(dma);
  dma.writeUint32 = (offset, value) => {
    settleTransfers();
    const timer = (offset - TIMER0) / 4;
    if (!isTimer(timer)) return writeUint32(offset, value);
    // A running timer keeps its place in the period, so a program that sets the rate often does not hold requests off.
    const before = periodOf(timer);
    const part = before && sinceRequest(timer, before) / before;
    writeUint32(offset, value);
    beganAt[timer] = clock.nanos - part * periodOf(timer);
    for (const channel of dma.channels) {
      if (channel.treq !== TREQ_TIMER0 + timer || !channel.active) continue;
      // Its next request is another one now, or none.
      alarmOf(channel).cancel();
      channel.scheduleTransfer();
    }
  };
}
