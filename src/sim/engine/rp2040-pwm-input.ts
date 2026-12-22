/**
 * The RP2040's PWM slices (datasheet 4.5), where rp2040js 1.3.3 gets them wrong. connectPwm() replaces those parts on one
 * emulator.
 *
 * Phase-correct counting (4.5.2.1). The count goes up to TOP and back down, at half the output frequency, so a period is
 * 2 x (TOP + 1) counts: it stands at TOP for two and at 0 for two, and CC and TOP are latched "on the 0 to 0 count
 * transition" (4.5.2.3). rp2040js's zigzag timer has a period of 2 x TOP, which is no time at all when TOP is 0 and hangs
 * the clock. It also wraps at other times, and nothing sets the output high. Here the timer only ever counts up, through
 * the phases of a period: 0 .. TOP are the way up, and TOP + 1 .. 2 x TOP + 1 the way down.
 *
 * Outputs (4.5.2.2). A pin is high while the count is below its compare level, from the moment the slice is on, where
 * rp2040js waits for the first wrap. It stays as it is while the slice is off.
 *
 * The B input (4.5.2.5). A slice can count the edges on its B pin, or run only while the pin is high, which is how a
 * Pico measures a frequency, a pulse width or a duty cycle. rp2040js has the modes but no pin change reaches them:
 * gpioOnInput() gives up when any slice's direction bit is set (`gpioDirection && 1 << index`), and they all are after
 * reset. Behind that, an edge count runs past TOP with no wrap or interrupt and goes on while the slice is off, its A
 * output does not follow it, writing DIV starts a stopped counter, a closing gate rounds the count, and a B pin given to
 * another function is still heard.
 *
 * The DMA request (4.5.2.7). A wrap asks the DMA for one transfer, "a one-cycle data request". rp2040js raises the request
 * and never drops it, so everything after the first wrap goes at once.
 */
import type { RP2040 } from "rp2040js";

const FUNCTION_PWM = 4;
/** DREQ_PWM_WRAP0, the first of the slices' eight DMA requests. */
const DREQ_PWM_WRAP = 24;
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
/** Timer32's mode for a count that goes up and wraps. */
const COUNT_UP = 0;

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
  callback: () => void;
  handleAlarm(): void;
  clockAlarm: { readonly nanos: number; scheduled: boolean; callback: () => void; schedule(deltaNanos: number): void; cancel(): void };
}
interface ChannelMethods {
  wrap(): void;
  updateDoubleBuffered(): void;
}
type Alarm = Channel["alarmA"];

/**
 * @param levelOf a pin's input level as last fed. Reading `inputValue` instead brings the pin up to the present first
 *   (see StepPinSync.beforePinRead), and may feed it: right before a register access, wrong while a level is being fed.
 * @param atOnce makes a change to several pins, which the circuit is to see as one.
 * @returns call it when the Pico has changed what a pin drives. The change can reach a slice's B pin, and the edge has to
 *   be counted now: the pin may be back where it was by the next read.
 */
export function connectPwm(rp2040: RP2040, levelOf: (gpio: number) => boolean, atOnce: (move: () => void) => void): () => void {
  const { pwm, gpio } = rp2040;
  // A slice hears those of its B pins that are given to the PWM, or-ed. Slice 7 has one (pinB2 is -1).
  const isHeard = (pin: number) => pin >= 0 && gpio[pin]!.functionSelect === FUNCTION_PWM;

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

    const { timer, alarmA, alarmB } = channel;
    // What is latched: the TOP being counted to, and whether the count comes back down from it.
    let top = channel.top;
    let phaseCorrect = false;
    const period = () => (phaseCorrect ? 2 * (top + 1) : top + 1);
    const tickNanos = () => (1e9 * timer.prescaler) / timer.frequency;
    /** Where the slice is in its period, with the part of a tick it is into the next. A stopped one is where it was put. */
    const phase = () => {
      const { baseValue, baseNanos } = timer as unknown as TimerFields;
      const ticks = timer.enable ? baseValue + (channel.clock.nanos - baseNanos) / tickNanos() : baseValue;
      const whole = Math.round(ticks);
      const exact = Math.abs(ticks - whole) < TICK_ROUNDING ? whole : ticks;
      return timer.enable ? exact % period() : exact;
    };
    const countNow = () => {
      const whole = Math.floor(phase());
      if (!phaseCorrect || whole <= top) return whole;
      return whole < period() ? period() - 1 - whole : whole - period(); // on the way down, or above TOP: see countFrom
    };
    /** Counts up from here. A count above TOP, which only a stopped slice keeps, goes past the phases of the way down. */
    const countFrom = (count: number) => timer.set(phaseCorrect && count > top ? period() + count : count);

    // The outputs fall at CC, and rise again as far from the other end of a phase-correct period.
    const PeriodicAlarm = alarmA.constructor as new (timer: Channel["timer"], callback: () => void) => Alarm;
    /** Moves an output at its compare level, and the other with it if it has the same one. */
    const cross = (isA: boolean, level: boolean) =>
      atOnce(() => {
        const both = alarmA.target === alarmB.target;
        if (isA || both) channel.setA(level);
        if (!isA || both) channel.setB(level);
      });
    (alarmA as unknown as AlarmFields).callback = () => cross(true, false);
    (alarmB as unknown as AlarmFields).callback = () => cross(false, false);
    const riseA = new PeriodicAlarm(timer, () => cross(true, true));
    const riseB = new PeriodicAlarm(timer, () => cross(false, true));
    const setAlarms = (a = alarmA.target, b = alarmB.target) => {
      for (const [fall, rise, cc] of [[alarmA, riseA, a], [alarmB, riseB, b]] as const) {
        const crossed = cc > 0 && cc <= top;
        fall.target = cc;
        fall.enable = crossed;
        rise.target = period() - cc;
        rise.enable = crossed && phaseCorrect;
      }
    };
    const setPeriod = (newTop: number, isPhaseCorrect: boolean, count: number) => {
      top = newTop;
      phaseCorrect = isPhaseCorrect;
      timer.top = period() - 1;
      countFrom(count);
      setAlarms();
    };
    setPeriod(top, false, 0);
    // rp2040js asks for its zigzag mode as it writes CSR.
    Object.defineProperty(timer, "mode", { configurable: true, get: () => COUNT_UP, set: () => {} });

    const setOutputs = (count = countNow()) =>
      atOnce(() => {
        channel.setA(count < alarmA.target);
        channel.setB(count < alarmB.target); // a B pin that is an input does not show it
      });
    const latch = (count: number) => {
      if (channel.topUpdated) setPeriod(channel.top, phaseCorrect, count <= channel.top ? count : 0);
      if (channel.ccUpdated) setAlarms(channel.cc & 0xffff, channel.cc >>> 16);
      channel.topUpdated = channel.ccUpdated = false;
    };
    const methods = channel as unknown as ChannelMethods;
    methods.updateDoubleBuffered = () => latch(countNow());
    methods.wrap = () => {
      pwm.channelInterrupt(channel.index);
      latch(0);
      setOutputs(0);
    };

    /** One edge, on a slice whose Timer32 is stopped: it neither wraps nor raises its alarms, so both happen here. */
    const countEdge = () => {
      if (++channel.tickCounter < timer.prescaler) return;
      channel.tickCounter -= timer.prescaler;
      const from = Math.floor(phase());
      const to = (from + 1) % period();
      shiftCount(timer, to - from);
      if (to === 0) methods.wrap();
      else setOutputs();
    };
    channel.gpioBChanged = () => {
      const level = channel.gpioBValue;
      if (level === channel.lastBValue) return;
      channel.lastBValue = level;
      if (!(channel.csr & CSR_EN)) return;
      if (channel.divMode === GATED) channel.updateEnable();
      else if (channel.divMode === (level ? RISING : FALLING)) countEdge();
    };

    const alarms = [alarmA, alarmB, riseA, riseB, channel.alarmBottom] as unknown as AlarmFields[];
    for (const alarm of alarms) {
      alarm.clockAlarm.callback = () => {
        alarm.clockAlarm.scheduled = false; // rp2040js leaves it set
        alarm.handleAlarm();
      };
    }
    /**
     * Before the timer is stopped or moved: raises the alarms phase() is past already. They are due a rounding error from
     * now, or now, behind the alarm of another slice that got here first.
     */
    const settleAlarms = () => {
      if (!timer.enable) return;
      for (const { clockAlarm } of alarms) {
        if (!clockAlarm.scheduled || clockAlarm.nanos - channel.clock.nanos >= TICK_ROUNDING * tickNanos()) continue;
        clockAlarm.cancel();
        clockAlarm.callback();
      }
    };

    // The timer can stop part way through a tick (a closed gate stops the divider there), and it goes on from there.
    // Timer32 rounds the count when it stops, so the part is put back, and its alarms are moved for it when it starts.
    const updateEnable = channel.updateEnable.bind(channel);
    channel.updateEnable = () => {
      settleAlarms();
      const wasRunning = timer.enable;
      const from = phase();
      const part = from - Math.floor(from);
      if (!wasRunning) shiftCount(timer, -part);
      updateEnable();
      if (!timer.enable) shiftCount(timer, from - timer.rawCounter);
      else if (!wasRunning && part > 0) {
        shiftCount(timer, part);
        for (const { clockAlarm } of alarms) {
          if (clockAlarm.scheduled) clockAlarm.schedule(clockAlarm.nanos - channel.clock.nanos - part * tickNanos());
        }
      }
      if (channel.csr & CSR_EN) setOutputs();
    };

    const readRegister = channel.readRegister.bind(channel);
    channel.readRegister = (offset) => (offset === CHN_CTR ? countNow() : readRegister(offset));

    const writeRegister = channel.writeRegister.bind(channel);
    /** Goes on from `at`, if the slice is on: setting Timer32's prescaler or count starts it, and from a whole count. */
    const resumeFrom = (at: number) => {
      timer.enable = false;
      shiftCount(timer, at - timer.rawCounter);
      channel.updateEnable();
    };
    channel.writeRegister = (offset, value) => {
      if (offset <= CHN_CTR) settleAlarms();
      const from = phase();
      const isPhaseCorrect = !!(value & CSR_PH_CORRECT);
      // Before the write, which may start the slice.
      if (offset === CHN_CSR && isPhaseCorrect !== phaseCorrect) {
        setPeriod(top, isPhaseCorrect, countNow());
        resumeFrom(timer.rawCounter + (from % 1));
      }
      if (offset === CHN_CTR) {
        countFrom(value & 0xffff);
        if (channel.csr & CSR_EN) setOutputs();
      } else writeRegister(offset, value);
      if (offset === CHN_DIV) resumeFrom(from);
    };

    for (const pin of [pinB1, pinB2]) {
      if (pin < 0) continue;
      // Called when the pin's function, overrides or pad change, any of which can change what the slice hears.
      const checkForUpdates = gpio[pin]!.checkForUpdates.bind(gpio[pin]);
      gpio[pin]!.checkForUpdates = () => {
        checkForUpdates();
        channel.gpioBChanged();
      };
    }
  }

  const channelInterrupt = pwm.channelInterrupt.bind(pwm);
  pwm.channelInterrupt = (index) => {
    channelInterrupt(index); // raises the request, which the channels that are waiting for it take there and then
    rp2040.dma.clearDREQ(DREQ_PWM_WRAP + index);
  };

  pwm.gpioOnInput = (index) => {
    if (index & 1) pwm.channels[(index >> 1) & 7]!.gpioBChanged(); // B pins are the odd ones: 1 and 17 are slice 0's
  };

  // An access that reads the count, or changes when it counts, sees the edges up to now.
  const readUint32 = pwm.readUint32.bind(pwm);
  pwm.readUint32 = (offset) => {
    // The channels' `en` can only be set, so rp2040js reads 0, and an atomic write to one slice's bit clears the others.
    if (offset === EN) return pwm.channels.reduce((bits, { csr, index }) => bits | ((csr & CSR_EN) << index), 0);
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
