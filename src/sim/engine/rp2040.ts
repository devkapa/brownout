/**
 * RP2040Mcu — a MicrocontrollerCore backed by rp2040js (Raspberry Pi Pico).
 *
 * This is the engine-coupling layer only: it maps the shared MicrocontrollerCore
 * contract onto rp2040js's GPIO/ADC/CPU so the MNA solver can drive and sample a
 * Pico exactly the way it already does an Arduino (avr8js). Firmware/MicroPython
 * loading (UF2 + the raw-REPL script path) is layered on top via `loadFirmware`
 * and is intentionally separable from the coupling so the coupling can be
 * unit-tested against real rp2040js without booting a full image.
 *
 * Clocking mirrors rp2040js's own Simulator.execute: each instruction returns a
 * cycle count and advances the SimulationClock (125 MHz => 8 ns/cycle), and WFI
 * fast-forwards to the next scheduled alarm. `step(seconds)` runs that loop for a
 * wall-clock budget so timers/ADC/USB alarms fire, honoring the same
 * outputs-valid-after-step / inputs-consumed-next-step phasing as ArduinoMcu.
 */

import { RP2040, Simulator, USBCDC, GPIOPin, GPIOPinState, ConsoleLogger, LogLevel } from "rp2040js";
import type { MicrocontrollerCore, PinDriveState, PinEvent, StepPinSync } from "./mcu.js";
import { bootromB1 } from "./rp2040-bootrom.js";
import { connectDmaTimers } from "./rp2040-dma-timers.js";
import { connectPwm } from "./rp2040-pwm-input.js";

const CLOCK_HZ = 125_000_000;
const CYCLE_NANOS = 1e9 / CLOCK_HZ;
// Safety cap on instructions per step() so a wild firmware can't wedge the worker.
const MAX_INSTRUCTIONS_PER_STEP = 8_000_000;
const PWM_SLICES = 8;
// Flash XIP base — where the UF2 boot2 lives and where the CPU jumps after boot.
const FLASH_XIP_BASE = 0x10000000;
// Full-scale result of the RP2040's 12-bit ADC.
const ADC_MAX_COUNT = 4095;
// RP2040 datasheet 4.9.5: the sensor's Vbe is 0.706 V at 27 °C, i.e. 876 counts against 3.3 V.
const ADC_TEMP_SENSOR_COUNTS_27C = Math.round((0.706 / 3.3) * ADC_MAX_COUNT);

// A pin's four bits in the IO bank's interrupt registers (RP2040 datasheet 2.19.6.1, INTR0).
const IRQ_LEVEL_LOW = 1 << 0;
const IRQ_EDGES = (1 << 2) | (1 << 3);

// Raw-REPL control bytes (MicroPython).
const CTRL_C = 0x03; // interrupt
const CTRL_A = 0x01; // enter raw REPL
const CTRL_D = 0x04; // execute the pasted block

// ── Pin map: Pico "gpN" name → GPIO index / ADC channel ───────────────────

interface PicoPinDef {
  index: number;
  /** ADC channel (0..3 => GP26..GP29) for analog reads; absent on digital-only pins. */
  adcChannel?: number;
}

// Header GPIOs GP0..GP22, the on-board LED GP25, and the three ADC-capable
// header pins GP26..GP28 (ADC0..2). GP23/24 (internal), GP29 (VSYS/ADC3) are
// omitted — not broken out on the Pico header.
const PIN_MAP: Record<string, PicoPinDef> = (() => {
  const m: Record<string, PicoPinDef> = {};
  for (let i = 0; i <= 22; i++) m[`gp${i}`] = { index: i };
  m["gp25"] = { index: 25 }; // on-board LED
  m["gp26"] = { index: 26, adcChannel: 0 };
  m["gp27"] = { index: 27, adcChannel: 1 };
  m["gp28"] = { index: 28, adcChannel: 2 };
  return m;
})();

/** Digital-capable header + LED pins. */
export const RP2040_IO_PINS: readonly string[] = Object.keys(PIN_MAP);
/** ADC-capable pins (GP26/27/28 => ADC0/1/2). */
export const RP2040_ANALOG_PINS: readonly string[] = Object.keys(PIN_MAP).filter(
  (id) => PIN_MAP[id].adcChannel != null,
);

function driveStateOf(state: GPIOPinState): PinDriveState {
  switch (state) {
    case GPIOPinState.High: return "out-high";
    case GPIOPinState.Low: return "out-low";
    case GPIOPinState.InputPullUp: return "input-pullup";
    case GPIOPinState.InputPullDown: return "input-pulldown";
    // A bus keeper depends on retained pad history that the circuit solver does
    // not yet expose. Leaving it high-Z is more honest than inventing a rail.
    default: return "input";
  }
}

// ── UF2 parsing (firmware image → flash) ──────────────────────────────────

const UF2_MAGIC_START0 = 0x0a324655;
const UF2_MAGIC_START1 = 0x9e5d5157;
const FLASH_BASE = 0x10000000;

/**
 * Parse a Raspberry Pi UF2 image and copy its payload into `flash` at the
 * offset each block targets (relative to 0x10000000). Non-flash blocks are
 * ignored. Returns the number of blocks applied.
 */
export function loadUF2IntoFlash(uf2: Uint8Array, flash: Uint8Array): number {
  const view = new DataView(uf2.buffer, uf2.byteOffset, uf2.byteLength);
  let applied = 0;
  for (let off = 0; off + 512 <= uf2.byteLength; off += 512) {
    if (
      view.getUint32(off, true) !== UF2_MAGIC_START0 ||
      view.getUint32(off + 4, true) !== UF2_MAGIC_START1
    ) {
      continue;
    }
    const targetAddr = view.getUint32(off + 12, true);
    const payloadSize = view.getUint32(off + 16, true);
    const dest = targetAddr - FLASH_BASE;
    if (dest < 0 || dest + payloadSize > flash.length) continue;
    flash.set(uf2.subarray(off + 32, off + 32 + payloadSize), dest);
    applied++;
  }
  return applied;
}

// ── RP2040Mcu ──────────────────────────────────────────────────────────────

export class RP2040Mcu implements MicrocontrollerCore {
  readonly ioPins = RP2040_IO_PINS;
  readonly analogPins = RP2040_ANALOG_PINS;

  private sim!: Simulator;
  private rp2040!: RP2040;
  private cdc!: USBCDC;
  private _firmware?: Uint8Array;
  private _pinEvents: PinEvent[] = [];
  private _lastLevel = new Map<string, 0 | 1 | null>();
  private _removeListeners: Array<() => void> = [];
  // H11 readback observer (see MicrocontrollerCore.setStepWriteObserver);
  // null unless the engine is shadowing a clocked part this core reads.
  private _writeObserver: ((events: readonly PinEvent[]) => void) | null = null;
  // Told of drive changes and pin reads inside a step (see MicrocontrollerCore.setStepPinSync).
  private _pinSync: StepPinSync | null = null;
  /** A pin is being given a level. A PIO program waiting for it looks at it there, and is to see that level. */
  private _givingLevel = false;
  /** Several pins are being moved at once, or a level is being fed. Nothing may be read from the circuit until that is done. */
  private _busy = false;
  // Has the PWM slices that count a pin see what drive changes did to it (see connectPwm).
  private _followDrives: () => void = () => {};
  /** The Pico drives something else since the slices were last shown. */
  private _unfollowed = false;
  // REPL feed state machine (see pumpRepl). Progressed once per step().
  private _serialOut = "";
  private _connected = false;
  private _pendingSource: string | null = null;
  private _replPhase: 0 | 1 | 2 = 0;
  private _nudgeCount = 0;
  // Reads the firmware armed on a USB OUT endpoint while the host had nothing
  // to send (endpoint -> byte count). Answered by send(); see boot().
  private _heldReads = new Map<number, number>();
  // REPL bytes not yet in USBCDC's tx FIFO, which holds 512 and drops the rest.
  private _txQueue: number[] = [];

  /** @param firmware optional UF2 image (e.g. MicroPython) to boot from flash. */
  constructor(firmware?: Uint8Array) {
    this._firmware = firmware;
    this.boot();
  }

  /**
   * (Re)build the emulator from scratch and boot the firmware. Used by the
   * constructor and reset(); a full rebuild is the reliable way to re-enumerate
   * USB so the REPL feed can re-run after reset().
   */
  private boot(): void {
    this.removeListeners();
    // Simulator owns a wired SimulationClock + RP2040; we drive its step loop
    // ourselves (never call Simulator.execute — that starts a setTimeout pacer).
    this.sim = new Simulator();
    this.rp2040 = this.sim.rp2040;
    // rp2040js defaults to a Debug-level ConsoleLogger, which prints every USB
    // transfer, SEV and unimplemented peripheral access: thousands of lines a
    // second while MicroPython boots, enough to stall the host. Keep errors only
    // (still thrown, as before).
    this.rp2040.logger = new ConsoleLogger(LogLevel.Error, true);
    // The boot ROM must be present: on reset the core reads the reset vector
    // from ROM at address 0. Then we jump straight into flash boot2.
    this.rp2040.loadBootrom(bootromB1);
    // ADC4 is the on-die temperature sensor. The engine never feeds it, and
    // rp2040js starts it at 0 counts (437 °C by the datasheet formula), so hold
    // it at room temperature. Set here so reset() re-seeds it too.
    this.rp2040.adc.channelValues[4] = ADC_TEMP_SENSOR_COUNTS_27C;
    connectDmaTimers(this.rp2040);
    // USB CDC exposes the MicroPython REPL (stdin/stdout) so runScript() can push
    // the student's program at runtime — no on-disk filesystem image needed.
    this.cdc = new USBCDC(this.rp2040.usbCtrl);
    this.cdc.onDeviceConnected = () => {
      this._connected = true;
    };
    this.cdc.onSerialData = (buf) => {
      this._serialOut += String.fromCharCode(...buf);
      if (this._serialOut.length > 8192) this._serialOut = this._serialOut.slice(-4096);
    };
    // USBCDC answers every read the firmware arms on its OUT endpoint 10 us
    // later, with an empty packet when there is nothing to send. TinyUSB re-arms
    // on each one, so a MicroPython program asleep in WFE took a USB interrupt
    // every ~28 us and its core was busy ~90% of the time: every Pico project ran
    // below real time. A real host sends OUT data only when it has some, so hold
    // the armed read until send() queues bytes. Each read also tops the FIFO up
    // from _txQueue, so a program longer than the FIFO arrives whole.
    const usb = this.rp2040.usbCtrl;
    const answerRead = usb.onEndpointRead;
    usb.onEndpointRead = (endpoint, byteCount) => {
      this.fillTxFifo();
      if (this.cdc.txFIFO.empty) this._heldReads.set(endpoint, byteCount);
      else answerRead?.(endpoint, byteCount);
    };
    if (this._firmware) {
      loadUF2IntoFlash(this._firmware, this.rp2040.flash);
      this.rp2040.core.PC = FLASH_XIP_BASE;
    }
    this._pinEvents = [];
    this._lastLevel.clear();
    this._serialOut = "";
    this._connected = false;
    this._replPhase = 0;
    this._nudgeCount = 0;
    this._heldReads.clear();
    this._txQueue = [];
    this.installListeners();
  }

  /** Copy a UF2 firmware image into flash and jump the core into flash boot2. */
  loadFirmware(uf2: Uint8Array): void {
    this._firmware = uf2;
    loadUF2IntoFlash(uf2, this.rp2040.flash);
    this.rp2040.core.PC = FLASH_XIP_BASE;
  }

  /**
   * Queue a MicroPython program to run. It is fed to the REPL (raw mode) once
   * the firmware has booted and USB has enumerated — driven across step() calls
   * so the contract stays synchronous. Re-queueing replaces the program on the
   * next boot; call reset() to re-run from a clean state.
   */
  runScript(source: string): void {
    this._pendingSource = source;
    this._replPhase = 0;
    this._nudgeCount = 0;
  }

  /** True once the queued program has been submitted to the REPL. */
  get scriptStarted(): boolean {
    return this._replPhase === 2;
  }

  private send(bytes: number[]): void {
    // Queue rather than sendSerialByte(): pushing a whole program into the
    // 512-byte FIFO dropped its tail and the Ctrl-D that runs it.
    for (const b of bytes) this._txQueue.push(b);
    // Answer the reads the firmware armed while there was nothing to send.
    // USBCDC ignores any that are not its data OUT endpoint, as it always has.
    const held = [...this._heldReads];
    this._heldReads.clear();
    for (const [endpoint, byteCount] of held) this.rp2040.usbCtrl.onEndpointRead?.(endpoint, byteCount);
  }

  /** Move queued REPL bytes into USBCDC's tx FIFO, as far as it has room. */
  private fillTxFifo(): void {
    const fifo = this.cdc.txFIFO;
    const n = Math.min(fifo.size - fifo.itemCount, this._txQueue.length);
    for (let i = 0; i < n; i++) fifo.push(this._txQueue[i]);
    this._txQueue.splice(0, n);
  }

  private pumpRepl(): void {
    if (this._pendingSource === null || !this._connected) return;
    if (this._replPhase === 0) {
      // MicroPython over USB CDC stays quiet until the host sends something, so
      // nudge with CR/LF until the REPL prompt appears, then enter raw mode.
      if (this._serialOut.includes(">>>")) {
        this.send([CTRL_C, CTRL_A]);
        this._replPhase = 1;
        return;
      }
      if (this._nudgeCount % 15 === 0) this.send([0x0d, 0x0a]);
      this._nudgeCount++;
      return;
    }
    if (this._replPhase === 1) {
      // Raw REPL is ready — paste the program and execute it (Ctrl-D).
      if (this._serialOut.includes("raw REPL")) {
        const src: number[] = [];
        for (let i = 0; i < this._pendingSource.length; i++) {
          src.push(this._pendingSource.charCodeAt(i) & 0xff);
        }
        this.send([...src, CTRL_D]);
        this._replPhase = 2;
      }
    }
  }

  step(seconds: number): void {
    this._pinEvents = [];
    const core = this.rp2040.core;
    const clock = this.sim.clock;
    const budgetNanos = seconds * 1e9;
    const startNanos = clock.nanos;
    this._pinSync?.stepBegins(startNanos * 1e-9);
    this.followDrives(); // a level fed between steps can have made a slice drive a pin
    let executed = 0;
    while (clock.nanos - startNanos < budgetNanos) {
      if (core.waiting) {
        // An alarm can be due already: a pin fed between steps can wrap a PWM slice, which starts a DMA transfer.
        clock.tick(0);
        if (!core.waiting) continue;
        const dn = clock.nanosToNextAlarm;
        if (!Number.isFinite(dn) || dn <= 0) break; // no pending work — idle out the budget
        const remaining = budgetNanos - (clock.nanos - startNanos);
        const beforeTick = clock.nanos;
        clock.tick(Math.min(dn, remaining));
        if (clock.nanos <= beforeTick) {
          // The residual interval can become smaller than one representable
          // increment at a large absolute timestamp. If an alarm is genuinely
          // due inside this budget, cross it with the smallest practical ULP-
          // scale tick so its callback can wake the core. Otherwise this step's
          // budget is exhausted to floating-point precision; the next call gets
          // a fresh budget and can continue toward the still-pending alarm.
          if (dn <= remaining) {
            const minimumAdvance = Math.max(
              Number.MIN_VALUE,
              2 * Number.EPSILON * Math.max(1, Math.abs(beforeTick)),
            );
            clock.tick(Math.max(dn, minimumAdvance));
          }
          if (clock.nanos <= beforeTick) break;
        }
        continue;
      }
      const cycles = core.executeInstruction();
      clock.tick((cycles || 1) * CYCLE_NANOS);
      if (++executed >= MAX_INSTRUCTIONS_PER_STEP) break;
    }
    this.pumpRepl();
  }

  pinDriveState(pin: string): PinDriveState {
    const def = PIN_MAP[pin];
    if (!def) return "input";
    return driveStateOf(this.rp2040.gpio[def.index].value);
  }

  setInputBit(pin: string, level: 0 | 1): void {
    const def = PIN_MAP[pin];
    if (!def) return;
    this.rp2040.gpio[def.index].setInputValue(level === 1);
  }

  /**
   * Feed an external analog voltage into an ADC pin. rp2040js reads
   * `channelValues` as raw 12-bit conversion results, so the voltage is
   * converted to counts against ADC_VREF. The engine does not model the
   * ADC_VREF pad separately; on the Pico it is the filtered 3V3 rail, which is
   * what the engine passes as `vcc`.
   */
  setAnalogVolts(pin: string, volts: number, vcc = 3.3): void {
    const def = PIN_MAP[pin];
    if (!def || def.adcChannel == null) return;
    const fraction = vcc > 0 ? Math.max(0, Math.min(1, volts / vcc)) : 0;
    this.rp2040.adc.channelValues[def.adcChannel] = Math.round(fraction * ADC_MAX_COUNT);
  }

  getStepPinEvents(): readonly PinEvent[] {
    return this._pinEvents;
  }

  /** H11 readback seam (see MicrocontrollerCore.setStepWriteObserver). */
  setStepWriteObserver(observer: ((events: readonly PinEvent[]) => void) | null): void {
    this._writeObserver = observer;
  }

  /** See MicrocontrollerCore.setStepPinSync. */
  setStepPinSync(sync: StepPinSync | null): void {
    this._pinSync = sync;
  }

  /** Drop the captured edges without advancing (see MicrocontrollerCore). */
  clearStepPinEvents(): void {
    this._pinEvents = [];
  }

  reset(): void {
    // Full rebuild (fresh Simulator/USB) so USB re-enumerates and any queued
    // program is re-fed to the REPL after the firmware re-boots.
    const pending = this._pendingSource;
    this.boot();
    this._pendingSource = pending;
  }

  /** Moves several pins at one moment: rp2040js moves them one by one, and the circuit is not to be asked in between. */
  private atOnce(move: () => void): void {
    const nested = this._busy;
    this._busy = true;
    try {
      move();
    } finally {
      this._busy = nested;
    }
    this.followDrives();
  }

  /**
   * Shows the slices that count a pin what the Pico drives now. A count can move the slice's A pin, which another slice
   * may count, so this goes on until nothing moves: a chain of all eight takes eight rounds.
   */
  private followDrives(): void {
    if (this._busy || this._givingLevel) return;
    for (let rounds = 0; this._unfollowed && rounds < PWM_SLICES; rounds++) {
      this._unfollowed = false;
      this._busy = true;
      try {
        this._followDrives();
      } finally {
        this._busy = false;
      }
    }
  }

  /** Brings pins up to date before they are read. That can feed a slice an edge, which moves its A pin and what is on it. */
  private bringUpToDate(pins: readonly string[]): void {
    for (let rounds = 0; rounds < PWM_SLICES; rounds++) {
      this.followDrives();
      this._pinSync?.beforePinRead(pins, this.sim.clock.nanos * 1e-9);
      if (!this._unfollowed || this._busy) return;
    }
  }

  private installListeners(): void {
    for (const [pin, def] of Object.entries(PIN_MAP)) {
      const gpio = this.rp2040.gpio[def.index];
      this.latchEdgesOnChange(pin, gpio);
      const remove = gpio.addListener((state, previous) => {
        // An output's input buffer sees what the pin drives. Once the pin lets go, the circuit's next level replaces it.
        if (state === GPIOPinState.High || state === GPIOPinState.Low) gpio.setInputValue(state === GPIOPinState.High);
        const level: 0 | 1 | null =
          state === GPIOPinState.High ? 1 : state === GPIOPinState.Low ? 0 : null;
        if (level !== this._lastLevel.get(pin)) {
          // S18b — PinEvent.cycle must be a wall-clock-equivalent counter so a
          // consumer can convert it to elapsed seconds via cycle/CLOCK_HZ (the
          // arduino.ts AVR core's contract, which hcsr04's TRIG cycle-event
          // path in sim-engine.ts relies on for BOTH cores). `core.cycles`
          // (CPU instruction-executed count) does NOT satisfy this for
          // RP2040: step()'s `core.waiting` branch advances `sim.clock` via
          // `clock.tick()` WITHOUT executing an instruction (the WFI/alarm
          // fast-forward used by time.sleep_us()/machine timers), so a
          // script that sleeps between two pin writes would under-count
          // elapsed time using `core.cycles` alone. `sim.clock.nanos` is
          // ticked on EVERY step() branch (instruction execution AND the
          // waiting fast-forward), so `nanos / CYCLE_NANOS` is the value
          // that is actually consistent with the "wall time" cycle/CLOCK_HZ
          // conversion downstream — same numeric contract as arduino.ts's
          // cpu.cycles (which has no such fast-forward and so is already
          // wall-time-equivalent as recorded).
          this._pinEvents.push({ pin, level, cycle: this.sim.clock.nanos / CYCLE_NANOS });
          this._lastLevel.set(pin, level);
          // H11 readback: hand the single event this drive change appended to
          // the observer, still inside the write that made it (the engine
          // regroups events into writes by cycle, exactly as the committed
          // replay does).
          if (this._writeObserver !== null) {
            this._writeObserver([this._pinEvents[this._pinEvents.length - 1]!]);
          }
        }
        this._pinSync?.driveChanged(pin, driveStateOf(state), driveStateOf(previous), this.sim.clock.nanos * 1e-9);
        this._unfollowed = true;
        this.followDrives();
      });
      this._removeListeners.push(remove);
    }
    // SIO's GPIO_IN and the PIO's IN pins read the whole bank through gpioValues, which reads each pin in turn; the
    // PIO's WAIT and JMP PIN, the PWM's B input and the STATUS registers read one pin's inputValue.
    const levelOf = Object.getOwnPropertyDescriptor(GPIOPin.prototype, "inputValue")!.get!;
    let inBank = false;
    for (const [pin, { index }] of Object.entries(PIN_MAP)) {
      const gpio = this.rp2040.gpio[index];
      Object.defineProperty(gpio, "inputValue", {
        configurable: true,
        get: () => {
          if (!inBank && !this._givingLevel) this.bringUpToDate([pin]);
          return levelOf.call(gpio) as boolean;
        },
      });
    }
    const bank = Object.getOwnPropertyDescriptor(RP2040.prototype, "gpioValues")!.get!;
    Object.defineProperty(this.rp2040, "gpioValues", {
      configurable: true,
      get: () => {
        this.bringUpToDate(RP2040_IO_PINS);
        inBank = true;
        try {
          return bank.call(this.rp2040) as number;
        } finally {
          inBank = false;
        }
      },
    });
    this._followDrives = connectPwm(this.rp2040, (index) => levelOf.call(this.rp2040.gpio[index]) as boolean, (move) => this.atOnce(move));
    const { sio } = this.rp2040;
    const writeSio = sio.writeUint32.bind(sio);
    sio.writeUint32 = (offset, value) => this.atOnce(() => writeSio(offset, value));
    const { adc } = this.rp2040;
    const convert = adc.onADCRead;
    adc.onADCRead = (channel) => {
      const pin = RP2040_ANALOG_PINS.find((id) => PIN_MAP[id].adcChannel === channel);
      if (pin !== undefined) this._pinSync?.beforeAdcSample(pin, this.sim.clock.nanos * 1e-9);
      convert(channel);
    };
  }

  /**
   * The chip latches an edge interrupt when the level its input buffer passes on changes. rp2040js latches one each
   * time a pin is given a level, and the engine gives every input its level once a step.
   */
  private latchEdgesOnChange(pin: string, gpio: GPIOPin): void {
    gpio.irqStatus = IRQ_LEVEL_LOW; // the level status of a pin nothing has raised, which rp2040js leaves blank
    let last = false;
    gpio.setInputValue = (value) => {
      const level = value && gpio.inputEnable;
      const { irqStatus, irqEnableMask } = gpio;
      const changed = level !== last;
      last = level;
      // The pad's own level is still to be recorded (it can move with the input buffer off), so mask the interrupt.
      if (!changed) gpio.irqEnableMask = 0;
      // The level can make the chip drive another pin (a PWM slice counts it), which is given that level in turn.
      const nested = this._givingLevel;
      this._givingLevel = true;
      try {
        GPIOPin.prototype.setInputValue.call(gpio, value);
      } finally {
        this._givingLevel = nested;
      }
      if (!changed) {
        gpio.irqStatus = irqStatus;
        gpio.irqEnableMask = irqEnableMask;
      }
    };
    // A program clears old edges before it turns an interrupt on, just after setting the pin up. What that did to the
    // line (a pull-up raising it) has to have happened by then, or it would arrive with the next step as an edge. A
    // handler clears the edge it was called for, which is no read of the line.
    gpio.updateIRQValue = (value) => {
      if (value & IRQ_EDGES && !(gpio.irqEnableMask & IRQ_EDGES)) this.bringUpToDate([pin]);
      GPIOPin.prototype.updateIRQValue.call(gpio, value);
    };
  }

  private removeListeners(): void {
    for (const remove of this._removeListeners) remove();
    this._removeListeners = [];
  }
}
