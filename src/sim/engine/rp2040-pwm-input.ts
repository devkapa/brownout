/**
 * The B input of the RP2040's PWM slices (datasheet 4.5.2.5): a slice can count the edges on its B pin, or run only
 * while the pin is high, which is how a Pico measures a frequency, a pulse width or a duty cycle.
 *
 * rp2040js 1.3.3 has the modes but no pin change reaches them: gpioOnInput() gives up when any slice's direction bit is
 * set (`gpioDirection && 1 << index`), and they all are after reset. Behind that, an edge count runs past TOP with no
 * wrap or interrupt and goes on while the slice is off, its A output does not follow it, writing DIV starts a stopped
 * counter, a closing gate rounds the count, and a B pin given to another function is still heard. connectPwmInputs()
 * replaces that path on one emulator.
 */
import type { RP2040 } from "rp2040js";

const FUNCTION_PWM = 4;
const CHANNEL_STRIDE = 0x14;
const CHN_CSR = 0x00;
const CHN_DIV = 0x04;
const CHN_CTR = 0x08;
const EN = 0xa0;
const CSR_EN = 1 << 0;
const CSR_PH_CORRECT = 1 << 1;
const CSR_DIVMODE = 3 << 4;
const FREE_RUNNING = 0;
const GATED = 1;
const RISING = 2;
const FALLING = 3;

type Channel = RP2040["pwm"]["channels"][number];

/** Ticks this close to a whole one are whole: sums of pulse lengths carry the clock's rounding. */
const TICK_ROUNDING = 1e-4;

/** What rp2040js declares private. */
interface TimerFields {
  baseValue: number;
  baseNanos: number;
}
/**
 * Moves a count without disturbing the alarms. Timer32.advance() is no use for that: from rp2040js 1.4.4 it schedules them
 * again.
 */
const shiftCount = (timer: Channel["timer"], ticks: number) => {
  (timer as unknown as TimerFields).baseValue += ticks;
};
interface AlarmFields {
  handleAlarm(): void;
  clockAlarm: { readonly nanos: number; readonly scheduled: boolean; schedule(deltaNanos: number): void };
}
interface ChannelMethods {
  wrap(): void;
}

/**
 * @param levelOf a pin's input level as last fed. Reading `inputValue` instead brings the pin up to the present first
 *   (see StepPinSync.beforePinRead), and may feed it: right before a register access, wrong while a level is being fed.
 * @returns call it when the Pico has changed what a pin drives. The change can reach a slice's B pin, and the edge has to
 *   be counted now: the pin may be back where it was by the next read.
 */
export function connectPwmInputs(rp2040: RP2040, levelOf: (gpio: number) => boolean): () => void {
  const { pwm, gpio } = rp2040;
  // A slice hears those of its B pins that are given to the PWM, or-ed. Slice 7 has one (pinB2 is -1).
  const isHeard = (pin: number) => pin >= 0 && gpio[pin]!.functionSelect === FUNCTION_PWM;

  const inputChanged = (channel: Channel) => {
    const level = channel.gpioBValue;
    if (level === channel.lastBValue) return;
    channel.lastBValue = level;
    if (!(channel.csr & CSR_EN)) return;
    if (channel.divMode === GATED) channel.updateEnable();
    else if (channel.divMode === (level ? RISING : FALLING)) countEdge(channel);
  };

  /** Brings a slice's B pins up to date, unless it does not listen to them before or after this access. */
  const syncInput = (channel: Channel, nextMode = FREE_RUNNING) => {
    if (channel.divMode === FREE_RUNNING && nextMode === FREE_RUNNING) return;
    if (isHeard(channel.pinB1)) void gpio[channel.pinB1]!.inputValue;
    if (isHeard(channel.pinB2)) void gpio[channel.pinB2]!.inputValue;
  };

  for (const channel of pwm.channels) {
    const { pinB1, pinB2 } = channel;
    Object.defineProperty(channel, "gpioBValue", {
      configurable: true,
      get: () => (isHeard(pinB1) && levelOf(pinB1)) || (isHeard(pinB2) && levelOf(pinB2)),
    });

    const { timer } = channel;
    const period = () => (channel.csr & CSR_PH_CORRECT ? Math.max(1, 2 * timer.top) : timer.top + 1);
    const tickNanos = () => (1e9 * timer.prescaler) / timer.frequency;
    /** The count with the part of a tick it is into the next, before a phase-correct one is folded at TOP. */
    const exactCount = () => {
      const { baseValue, baseNanos } = timer as unknown as TimerFields;
      const count = timer.enable ? baseValue + (channel.clock.nanos - baseNanos) / tickNanos() : baseValue;
      const whole = Math.round(count);
      return (Math.abs(count - whole) < TICK_ROUNDING ? whole : count) % period();
    };
    const alarms = [channel.alarmA, channel.alarmB, channel.alarmBottom] as unknown as AlarmFields[];

    // A closed gate stops the divider part way through a tick, and it goes on from there. Timer32 rounds the count
    // when it stops, so the part is put back, and its alarms are moved for it when it starts.
    const updateEnable = channel.updateEnable.bind(channel);
    channel.updateEnable = () => {
      const count = exactCount();
      const part = count - Math.floor(count);
      const wasRunning = timer.enable;
      if (wasRunning && channel.divMode === GATED && !(channel.csr & CSR_EN && channel.gpioBValue)) {
        // The count has rounded up to one whose alarm is still a rounding error away.
        for (const alarm of alarms) {
          const { nanos, scheduled } = alarm.clockAlarm;
          const left = nanos - channel.clock.nanos;
          if (scheduled && left > 0 && left < TICK_ROUNDING * tickNanos()) alarm.handleAlarm();
        }
      }
      if (!wasRunning) shiftCount(timer, -part);
      updateEnable();
      if (channel.divMode >= RISING && channel.csr & CSR_EN) setOutputA(channel);
      if (channel.divMode !== GATED) return;
      if (!timer.enable) shiftCount(timer, count - timer.rawCounter);
      else if (!wasRunning) {
        shiftCount(timer, part);
        for (const { clockAlarm } of alarms) {
          if (clockAlarm.scheduled) clockAlarm.schedule(clockAlarm.nanos - channel.clock.nanos - part * tickNanos());
        }
      }
    };

    const readRegister = channel.readRegister.bind(channel);
    channel.readRegister = (offset) => {
      if (offset !== CHN_CTR || channel.divMode !== GATED) return readRegister(offset);
      const count = Math.floor(exactCount());
      return channel.csr & CSR_PH_CORRECT && count > timer.top ? 2 * timer.top - count : count;
    };

    const writeRegister = channel.writeRegister.bind(channel);
    channel.writeRegister = (offset, value) => {
      const count = exactCount();
      writeRegister(offset, value);
      if (offset !== CHN_DIV) return;
      // Setting Timer32's prescaler starts it, from a rounded count.
      if (channel.divMode !== FREE_RUNNING) {
        timer.enable = false;
        shiftCount(timer, count - timer.rawCounter);
      }
      channel.updateEnable();
    };

    for (const pin of [pinB1, pinB2]) {
      if (pin < 0) continue;
      // Called when the pin's function, overrides or pad change, any of which can change what the slice hears.
      const checkForUpdates = gpio[pin]!.checkForUpdates.bind(gpio[pin]);
      gpio[pin]!.checkForUpdates = () => {
        checkForUpdates();
        inputChanged(channel);
      };
    }
  }

  pwm.gpioOnInput = (index) => {
    if (index & 1) inputChanged(pwm.channels[(index >> 1) & 7]!); // B pins are the odd ones: 1 and 17 are slice 0's
  };

  // An access that reads the count, or changes when it counts, sees the edges up to now.
  const readUint32 = pwm.readUint32.bind(pwm);
  pwm.readUint32 = (offset) => {
    if (offset < EN && offset % CHANNEL_STRIDE === CHN_CTR) syncInput(pwm.channels[Math.floor(offset / CHANNEL_STRIDE)]!);
    return readUint32(offset);
  };
  const writeUint32 = pwm.writeUint32.bind(pwm);
  pwm.writeUint32 = (offset, value) => {
    if (offset < EN) {
      const register = offset % CHANNEL_STRIDE;
      const nextMode = register === CHN_CSR ? value & CSR_DIVMODE : FREE_RUNNING;
      if (register <= CHN_CTR) syncInput(pwm.channels[Math.floor(offset / CHANNEL_STRIDE)]!, nextMode);
    } else if (offset === EN) for (const channel of pwm.channels) syncInput(channel);
    writeUint32(offset, value);
  };

  return () => {
    for (const channel of pwm.channels) if (channel.csr & CSR_EN) syncInput(channel);
  };
}

/** One edge, on a slice whose Timer32 is stopped: it neither wraps nor raises its alarms, so both happen here. */
function countEdge(channel: Channel): void {
  const { timer } = channel;
  if (++channel.tickCounter < timer.prescaler) return;
  channel.tickCounter -= timer.prescaler;
  const period = channel.csr & CSR_PH_CORRECT ? Math.max(1, 2 * timer.top) : timer.top + 1;
  const from = timer.rawCounter;
  const to = (from + 1) % period;
  shiftCount(timer, to - from);
  if (to === 0) (channel as unknown as ChannelMethods).wrap();
  setOutputA(channel);
}

/** A is high while the count is below its compare level. */
function setOutputA(channel: Channel): void {
  channel.setA(channel.timer.counter < channel.alarmA.target);
}
