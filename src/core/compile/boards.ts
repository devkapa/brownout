/**
 * The MCU boards (W4-AVR P2, core/README.md "MCU boards"): `arduino_uno`
 * (code 100) and `arduino_nano` (101). The board record carries the pins
 * classic stamps (`5v`, `gnd`, `d0..d13`, `a0..a5`, and the Nano's analog-only
 * `a6 a7`), params `[vcc, usb_power, idle_current]` and the blob
 * `[slotBase, pinFlags x L, flash words...]`: the hex parsed to the 16384
 * program words of the ATmega328P's flash (`parseIntelHex`, zero-filled;
 * classic's buffer is 32768 words, the upper half always zero).
 * Pins classic never stamps (`vin`, `3v3`, `aref`, `io_ref`, `reset`) are not
 * in the record; `gnd2` and `reset2` are net unions (graph.ts), not stamps.
 *
 * The supply is existing records, no new solver physics (classic `stamp`,
 * case "arduino_uno"): with `usb_power` on, the Uno's USB branch is a
 * `voltage_source` of `vcc` behind `unoUsbPathResistance(false)` into `5v`
 * (an internal node `m` between them, topology.ts): the host and FET
 * resistance into a second internal node, then F1 (W4AVR-25) as a `ptc_fuse`
 * record of classic's `UNO_USB_PTC_R` and `UNO_USB_PTC_I_HOLD`, so it trips and
 * recovers on the slow pass's PTC as classic's `_updateUnoUsbPolyfuse` runs
 * the shared `advancePtcTrip` on the same series current (ptc.ts), and
 * `getPtcTripped()` names the board. With USB off the Uno still compiles F1, both terminals on `5v` (unplugged,
 * there is no F1 node and nothing to drive it), so it carries no current: classic keeps F1's state by the board's id while unplugged and cools it at
 * I = 0 (W4AVR-27), so a fuse unplugged tripped is still tripped when replugged within 2 s; carry.ts moves F1's
 * record by its own identity across the toggle. Every board has its
 * idle load `_stampBoardIdleLoad`: a resistor `5v`-`gnd` of
 * `max(0.01, vcc / idleCurrent)` while `idleCurrent > 0`. The Nano's USB path
 * is the same source behind `NANO_USB_HOST_R` into a second internal node VUSB,
 * then its Schottky D1 into `5v` as a `led` record (`nanoSchottkyParams`).
 * The board's `elementI` is the USB source record's current alone (classic
 * publishes `x[k]` of the `:usb` branch), readout.ts.
 */

import { ARDUINO_IO_PINS, parseIntelHex } from "../../sim/engine/arduino.js";
import { dhtAmbient } from "../../sim/engine/devices/dht.js";
import { bmp280Ambient } from "../../sim/engine/devices/bmp280.js";
import { icBaseParams } from "./ics.js";
import { specsForComponent } from "../../sim/engine/sim-engine.js";
import { CORE_IC_PARAM, CORE_KIND_CODES, CORE_LED_PARAM, CORE_LED_PARAM_COUNT } from "../kinds.js";
import type { ProgramPinInput } from "../format.js";
import type { KindCompileContext, SimComponent } from "./seam.js";
import { deadBandHashPrefix, nanoVusbNodeKey, openPinHashPrefix, unoF1NodeKey } from "./topology.js";

export const BOARD_KINDS: ReadonlySet<string> = new Set(["arduino_uno", "arduino_nano"]);

/** Classic MCU_BOARD_IDLE_CURRENT_A. */
const IDLE_CURRENT_A: Readonly<Record<string, number>> = { arduino_uno: 0.045, arduino_nano: 0.02 };
/** Classic unoUsbPathResistance less F1: host 0.2 + FET 0.07 ohm. */
const UNO_USB_HOST_FET_R = 0.2 + 0.07;
/** Classic UNO_USB_PTC_R and UNO_USB_PTC_I_HOLD (the MF-MSMF050-2), as `ptc_fuse` params `[rNormal, iHold]`. */
const UNO_USB_PTC: readonly number[] = [0.15, 0.5];
/** Classic NANO_USB_HOST_R: the host 0.2 ohm plus D1's lumped bulk 0.07 ohm. */
const NANO_USB_HOST_R = 0.2 + 0.07;
/** Classic NANO_USB_SCHOTTKY_IS / _N and SCHOTTKY_FIT_VT_25C (the MBR0520LT1 fit, at 25 C whatever the ambient). */
const NANO_SCHOTTKY_IS = 2.4e-6;
const NANO_SCHOTTKY_N = 1.0;
const SCHOTTKY_FIT_VT = 0.025693;
/** core/src/devices/led.rs `K_B_OVER_Q` and `NOMINAL_TEMP_C` (classic's own). */
const K_B_OVER_Q = 8.617_333_262_145e-5;
const NOMINAL_TEMP_C = 25;
/** The ATmega328P's flash in program words (the record's cap). */
const BOARD_FLASH_WORDS = 16384;

const DIGITAL = Array.from({ length: 14 }, (_, i) => `d${i}`);
const ANALOG = Array.from({ length: 6 }, (_, i) => `a${i}`);

/** The board's logic pins in record order. */
export function boardLogicPins(kind: string): string[] {
  return kind === "arduino_nano" ? [...DIGITAL, ...ANALOG, "a6", "a7"] : [...DIGITAL, ...ANALOG];
}

function internalPin(node: number, componentId: string, tag: string): ProgramPinInput {
  return { node, open: false, openHigh: false, openHash: openPinHashPrefix(componentId, tag), deadHash: deadBandHashPrefix(componentId, tag) };
}

/**
 * The Nano's D1 as `led` params: classic stamps `stampDiodeShockley(Is 2.4e-6, n 1.0, Vt 0.025693)` with the default
 * `vSat = 40 n Vt`, at that Vt whatever the ambient. The core's junction law (led.rs `JunctionLaw::at`) takes
 * `vtn = n * thermal_voltage(ambient)` and, with `isSet`, `Is = saturation_current_at_temperature(is, ambient, n)`, so
 * `n` is classic's `n Vt` over this ambient's Vt and `is` is 2.4e-6 over that law's own scale factor (1 at 25 C, where
 * `is` is exact). `vf` 0 floors at 50 mV, far under `35 vtn`, so `vsat = 40 vtn` as classic; `iRated` 0 is no damage
 * limit (classic never fails D1). No thermal record: its junction stays at the ambient.
 */
export function nanoSchottkyParams(ambientC: number): number[] {
  const t = Math.max(ambientC + 273.15, 1);
  const tNom = NOMINAL_TEMP_C + 273.15;
  const n = (NANO_SCHOTTKY_N * SCHOTTKY_FIT_VT) / (K_B_OVER_Q * t);
  const nn = Math.max(n, 0.1);
  const exponent = Math.min(80, Math.max(-80, (1.11 / (nn * K_B_OVER_Q)) * (1 / tNom - 1 / t)));
  const scale = Math.pow(t / tNom, 3 / nn) * Math.exp(exponent);
  const params = new Array<number>(CORE_LED_PARAM_COUNT).fill(0);
  params[CORE_LED_PARAM.n] = n;
  params[CORE_LED_PARAM.isSet] = 1;
  params[CORE_LED_PARAM.is] = NANO_SCHOTTKY_IS / scale;
  return params;
}

/** A board pin is never open: the board's own supply and drivers are on it, and classic reads it as a node. */
function boardPin(ctx: KindCompileContext, component: SimComponent, pinId: string): ProgramPinInput {
  return { ...ctx.pin(component.kind, component.id, pinId), open: false, openHigh: false };
}

export function compileBoardKind(ctx: KindCompileContext, component: SimComponent, componentIndex: number): void {
  const kind = component.kind;
  const declared = new Set(component.pins.map((p) => p.id));
  const logic = boardLogicPins(kind);
  if (![..."5v gnd".split(" "), ...logic].every((id) => declared.has(id))) {
    ctx.reasons.add(`topology:ic-pins:${component.id}`);
    return;
  }
  const usb = Number(component.params.usb_power ?? 1) !== 0;
  const vcc = Number(component.params.vcc ?? 5);
  const idle = Math.max(0, Number(component.params.idleCurrent ?? IDLE_CURRENT_A[kind]));
  if (!Number.isFinite(vcc) || !(vcc > 0) || !Number.isFinite(idle)) {
    ctx.reasons.add(`malformed:${component.id}:non-finite-board-params`);
    return;
  }
  const hex = String(component.params.hex ?? "");
  let flash: Uint8Array;
  try {
    flash = parseIntelHex(hex);
  } catch {
    ctx.reasons.add(`malformed:${component.id}:hex`);
    return;
  }
  // classic's image is avr8js's 32768-word buffer; the ATmega328P has 16384
  // words of flash, the record's cap, so a hex reaching past it declines.
  const words: number[] = [];
  for (let i = 0; i + 1 < flash.length; i += 2) words.push(flash[i]! | (flash[i + 1]! << 8));
  if (words.slice(BOARD_FLASH_WORDS).some((w) => w !== 0)) {
    ctx.reasons.add(`malformed:${component.id}:hex-past-flash`);
    return;
  }
  words.length = Math.min(words.length, BOARD_FLASH_WORDS);

  const v5 = boardPin(ctx, component, "5v");
  const gnd = boardPin(ctx, component, "gnd");
  ctx.addComponentDevice(component, {
    kindCode: CORE_KIND_CODES[kind as "arduino_uno" | "arduino_nano"],
    componentIndex,
    pins: [v5, gnd, ...logic.map((id) => boardPin(ctx, component, id))],
    params: [vcc, usb ? 1 : 0, idle],
    // The board publishes no digital slot in P2: the base is carried, unread.
    blob: [ctx.digitalSlots.count, ...logic.map(() => 0), ...words],
  });
  if (usb) {
    const m = ctx.built.internalNodes.get(component.id);
    if (m === undefined) throw new Error(`compileBoardKind: ${component.id} has no USB node`);
    const mPin = internalPin(m, component.id, "\u0000usb");
    ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.voltage_source, componentIndex, pins: [mPin, gnd], params: [vcc] });
    if (kind === "arduino_uno") {
      const f1 = ctx.built.internalNodes.get(unoF1NodeKey(component.id));
      if (f1 === undefined) throw new Error(`compileBoardKind: ${component.id} has no F1 node`);
      const f1Pin = internalPin(f1, component.id, "\u0000f1");
      ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.resistor, componentIndex, pins: [mPin, f1Pin], params: [UNO_USB_HOST_FET_R] });
      ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.ptc_fuse, componentIndex, pins: [f1Pin, v5], params: [...UNO_USB_PTC] });
    } else {
      const vusb = ctx.built.internalNodes.get(nanoVusbNodeKey(component.id));
      if (vusb === undefined) throw new Error(`compileBoardKind: ${component.id} has no VUSB node`);
      const vusbPin = internalPin(vusb, component.id, "\u0000vusb");
      ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.resistor, componentIndex, pins: [mPin, vusbPin], params: [NANO_USB_HOST_R] });
      ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.led, componentIndex, pins: [vusbPin, v5], params: nanoSchottkyParams(ctx.ambientC) });
    }
  } else if (kind === "arduino_uno") {
    ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.ptc_fuse, componentIndex, pins: [v5, v5], params: [...UNO_USB_PTC] });
  }
  if (idle > 0) {
    ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.resistor, componentIndex, pins: [v5, gnd], params: [Math.max(0.01, vcc / idle)] });
  }
}

/** Classic dht.ts `PULL_UP_OHMS`: the module's DATA-to-VCC resistor, there whether or not it is supplied. */
const DHT_PULL_UP_OHMS = 10_000;

/**
 * The DHT11/DHT22 module (W4AVR-30), as classic's dht.ts and `_routeI2cBuses` have it:
 *  - the 10 kohm DATA-VCC pull-up, a `resistor` record while both pins are wired (classic skips an open pin);
 *  - a `dht` record `[vcc, gnd, data]`: its supply load (10 kohm VCC-GND while its IC power window holds, the
 *    core's `Family::Part`) and the board link `[board component + 1, board pin]` in its blob: the first board,
 *    in circuit order, with an I/O pin (`ARDUINO_IO_PINS`, the record's logic-pin order) on DATA's net. That
 *    board attaches the sensor to the pin and feeds it power, power-up time and the ambient params. W4AVR-34: every
 *    such board, a `[board + 1, pin]` pair each, as classic attaches the one sensor to each (each board here keeps
 *    its own copy of it).
 */
export function compileDhtKind(ctx: KindCompileContext, component: SimComponent, componentIndex: number): void {
  const declared = new Set(component.pins.map((p) => p.id));
  if (!["vcc", "gnd", "data"].every((id) => declared.has(id))) {
    ctx.reasons.add(`topology:ic-pins:${component.id}`);
    return;
  }
  const variant = Number(component.params.variant ?? 22) === 11 ? 11 : 22;
  const { humidity, celsius } = dhtAmbient(component.params);
  const vcc = ctx.pin(component.kind, component.id, "vcc");
  const gnd = ctx.pin(component.kind, component.id, "gnd");
  const data = ctx.pin(component.kind, component.id, "data");
  // W4AVR-34: `[board + 1, pin]` for every board with an I/O pin on DATA (classic's pin targets on each).
  const links: number[] = [];
  if (!data.open && data.node !== 0) {
    ctx.circuit.components.forEach((c, index) => {
      if (!BOARD_KINDS.has(c.kind)) return;
      const at = ARDUINO_IO_PINS.findIndex((id) => {
        if (!c.pins.some((p) => p.id === id)) return false;
        const p = ctx.pin(c.kind, c.id, id);
        return !p.open && p.node === data.node;
      });
      if (at >= 0) links.push(index + 1, at);
    });
  }
  if (!vcc.open && !data.open) {
    ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.resistor, componentIndex, pins: [data, vcc], params: [DHT_PULL_UP_OHMS] });
  }
  ctx.addComponentDevice(component, {
    kindCode: CORE_KIND_CODES.dht,
    componentIndex,
    pins: [vcc, gnd, data],
    params: [...icBaseParams(component), variant, humidity, celsius],
    blob: [ctx.digitalSlots.count, 0, ...(links.length > 0 ? links : [0, 0])],
  });
}

/**
 * The hobby servo (W4AVR-40), as classic's electromech-audio.ts `servoModel` has it: a `servo` record `[vplus, gnd,
 * sig]` whose supply load is the idle resistor (classic stamps `idleR` unpowered too, so the record's power window
 * always holds) and, switched by the board while its copy of the shaft moves powered, the rest of
 * `nominalVoltage / movingCurrent`; classic's params with their defaults (the catalog's `vcc_range` for the nominal
 * and minimum supply) in its params, and the board link `[board component + 1, board pin]` in its blob: the board
 * whose I/O pin is on SIG's net. That board decodes SIG from its own cycle-stamped edges and moves the shaft. A SIG no
 * board pin drives, on two boards' pins, or any non-finite param: declined (classic samples such a SIG at 2 V each
 * step, which the core does not port).
 */
export function compileServoKind(ctx: KindCompileContext, component: SimComponent, componentIndex: number): void {
  const declared = new Set(component.pins.map((p) => p.id));
  if (!["sig", "vplus", "gnd"].every((id) => declared.has(id))) {
    ctx.reasons.add(`topology:ic-pins:${component.id}`);
    return;
  }
  const sig = ctx.pin(component.kind, component.id, "sig");
  const vplus = ctx.pin(component.kind, component.id, "vplus");
  const gnd = ctx.pin(component.kind, component.id, "gnd");
  const links: number[] = [];
  if (!sig.open && sig.node !== 0) {
    ctx.circuit.components.forEach((c, index) => {
      if (!BOARD_KINDS.has(c.kind)) return;
      const at = ARDUINO_IO_PINS.findIndex((id) => {
        if (!c.pins.some((p) => p.id === id)) return false;
        const p = ctx.pin(c.kind, c.id, id);
        return !p.open && p.node === sig.node;
      });
      if (at >= 0) links.push(index + 1, at);
    });
  }
  if (links.length !== 2) {
    ctx.reasons.add(`topology:servo-sig:${component.id}`);
    return;
  }
  const p = component.params;
  const specs = specsForComponent(component);
  const idleR = Math.max(1, Number(p.idleR ?? 330));
  const nominal = Math.max(0.1, Number(p.nominalVoltage ?? specs?.vcc_range?.nominal ?? 4.8));
  const movingCurrent = Math.max(0, Number(p.movingCurrent ?? 0.15));
  const movingR = movingCurrent > 0 ? Math.max(0.1, nominal / movingCurrent) : idleR;
  const minOp = Math.max(0, Number(p.minimumOperatingVoltage ?? specs?.vcc_range?.min ?? 4.5));
  const minAngle = Number(p.minAngle ?? 0);
  const maxAngle = Math.max(minAngle, Number(p.maxAngle ?? 180));
  const servo = [
    idleR,
    movingR,
    nominal,
    minOp,
    Number(p.minPulseMs ?? 1.0),
    Number(p.maxPulseMs ?? 2.0),
    minAngle,
    maxAngle,
    Math.max(0, Number(p.maxSpeedDegPerSecond ?? p.speedDegPerSecond ?? 600)),
    // W4AVR-42: the classic step the run mirrors (a move one step finishes is snapped, servo.rs `settle`).
    ctx.stepS,
  ];
  if (!servo.every(Number.isFinite)) {
    ctx.reasons.add(`topology:servo-params:${component.id}`);
    return;
  }
  const base = icBaseParams(component);
  // A window that always holds: the idle load is classic's whatever the supply.
  base[CORE_IC_PARAM.vccMin] = -1e9;
  base[CORE_IC_PARAM.vccMax] = 1e9;
  ctx.addComponentDevice(component, {
    kindCode: CORE_KIND_CODES.servo,
    componentIndex,
    pins: [vplus, gnd, sig],
    params: [...base, ...servo],
    blob: [ctx.digitalSlots.count, 0, ...links],
  });
}

/** W4AVR-39: a MAX7219 record's lines, in its logic-pin order (core/src/mcu/avr/max7219.rs' roles). */
const MAX7219_LINES = ["din", "clk", "cs"] as const;

/**
 * The MAX7219 LED driver (W4AVR-39), as classic's digital-ics.ts `max7219Model` has it: a `max7219` record
 * `[vcc, gnd, din, clk, cs]` whose one driver is its 150 ohm VCC-GND supply load while its IC power window holds
 * (`Family::Part`), and the board link in its blob after the three pin flags: `[board component + 1, pin x3]`, each
 * line's I/O pin on that board. That board decodes the frames from its own cycle-ordered edges (classic's
 * `mergedDisplayEvents` replay). Declined (`topology:max7219-bus`): any line open or not on exactly one I/O pin of
 * the one board the others are on (classic samples such a line once a step, or a floating one at random, which the
 * core does not port).
 */
export function compileMax7219Kind(ctx: KindCompileContext, component: SimComponent, componentIndex: number): void {
  const declared = new Set(component.pins.map((p) => p.id));
  if (!["vcc", "gnd", ...MAX7219_LINES].every((id) => declared.has(id))) {
    ctx.reasons.add(`topology:ic-pins:${component.id}`);
    return;
  }
  const vcc = ctx.pin(component.kind, component.id, "vcc");
  const gnd = ctx.pin(component.kind, component.id, "gnd");
  const lines = MAX7219_LINES.map((id) => ctx.pin(component.kind, component.id, id));
  let board = -1;
  const pins: number[] = [];
  for (const line of lines) {
    const on: Array<[number, number]> = [];
    if (!line.open && line.node !== 0) {
      ctx.circuit.components.forEach((c, index) => {
        if (!BOARD_KINDS.has(c.kind)) return;
        ARDUINO_IO_PINS.forEach((id, at) => {
          if (!c.pins.some((p) => p.id === id)) return;
          const p = ctx.pin(c.kind, c.id, id);
          if (!p.open && p.node === line.node) on.push([index, at]);
        });
      });
    }
    if (on.length !== 1 || (board >= 0 && on[0]![0] !== board)) {
      ctx.reasons.add(`topology:max7219-bus:${component.id}`);
      return;
    }
    board = on[0]![0];
    pins.push(on[0]![1]);
  }
  ctx.addComponentDevice(component, {
    kindCode: CORE_KIND_CODES.max7219,
    componentIndex,
    pins: [vcc, gnd, ...lines],
    params: icBaseParams(component),
    blob: [ctx.digitalSlots.count, ...MAX7219_LINES.map(() => 0), board + 1, ...pins],
  });
}

/** W4AVR-38: an HD44780 record's bus lines, in its logic-pin order (core/src/mcu/avr/hd44780.rs' roles). */
const HD44780_BUS = ["rs", "e", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"] as const;
/** core/src/mcu/avr/hd44780.rs `NO_PIN`: an open data line. */
const HD44780_NO_PIN = 20;
/** W4AVR-42: core/src/mcu/avr/hd44780.rs `RAIL_PIN`: a data line on a rail (ground, or a board's 5V, 3V3 or GND). */
const HD44780_RAIL_PIN = 21;
/** W4AVR-42: a board's rail pins, a data line on whose net is held at that rail. */
const BOARD_RAIL_PINS = ["5v", "3v3", "gnd"] as const;

/** W4AVR-42: whether `node` is ground or a board's rail (`BOARD_RAIL_PINS`). */
function onRail(ctx: KindCompileContext, node: number): boolean {
  if (node === 0) return true;
  return ctx.circuit.components.some(
    (c) =>
      BOARD_KINDS.has(c.kind) &&
      BOARD_RAIL_PINS.some((id) => {
        if (!c.pins.some((p) => p.id === id)) return false;
        const p = ctx.pin(c.kind, c.id, id);
        return !p.open && p.node === node;
      }),
  );
}

/**
 * The HD44780 16x2 character LCD (W4AVR-38), as classic's digital-ics.ts `hd44780Model` has it: an `hd44780` record
 * `[vdd, vss, rs, e, d0..d7, rw]` whose drivers are its 200 ohm VDD-VSS supply load and (EDGEIC6c) a pull-up from VDD
 * on each connected line but E, while its IC power window holds (`Family::Part`; R/W is in the record for its pull-up
 * alone), and the board link in its blob after the eleven pin flags: `[board component + 1, pin x10]`, each bus
 * line's I/O pin on that board (20 for an open data line, HIGH by its pull-up on both paths, EDGEIC6c; W4AVR-42, 21
 * for a data line on a rail: ground or a board's 5V, 3V3 or GND, read at its volts as classic samples it). That board
 * decodes the bus from its own cycle-ordered edges (classic's `mergedDisplayEvents` replay). Declined
 * (`topology:hd44780-bus`): RS or E open, or any other connected line not on exactly one I/O pin of the one board the others
 * are on (classic samples such a bus once a step, or a floating E at random, which the core does not port).
 */
export function compileHd44780Kind(ctx: KindCompileContext, component: SimComponent, componentIndex: number): void {
  const declared = new Set(component.pins.map((p) => p.id));
  if (!["vdd", "vss", ...HD44780_BUS, "rw"].every((id) => declared.has(id))) {
    ctx.reasons.add(`topology:ic-pins:${component.id}`);
    return;
  }
  const vdd = ctx.pin(component.kind, component.id, "vdd");
  const vss = ctx.pin(component.kind, component.id, "vss");
  const bus = HD44780_BUS.map((id) => ctx.pin(component.kind, component.id, id));
  let board = -1;
  const pins: number[] = [];
  let ok = !bus[0]!.open && !bus[1]!.open;
  for (const line of bus) {
    if (!ok) break;
    if (line.open) {
      pins.push(HD44780_NO_PIN);
      continue;
    }
    const on: Array<[number, number]> = [];
    if (line.node !== 0) {
      ctx.circuit.components.forEach((c, index) => {
        if (!BOARD_KINDS.has(c.kind)) return;
        ARDUINO_IO_PINS.forEach((id, at) => {
          if (!c.pins.some((p) => p.id === id)) return;
          const p = ctx.pin(c.kind, c.id, id);
          if (!p.open && p.node === line.node) on.push([index, at]);
        });
      });
    }
    // W4AVR-42: a data line tied to a rail (D0-D3 on GND in 4-bit use) runs on classic, its level the rail's: no board
    // pin, its volts read on a sampled evaluation.
    if (on.length === 0 && bus.indexOf(line) >= 2 && onRail(ctx, line.node)) {
      pins.push(HD44780_RAIL_PIN);
      continue;
    }
    if (on.length !== 1 || (board >= 0 && on[0]![0] !== board)) ok = false;
    else {
      board = on[0]![0];
      pins.push(on[0]![1]);
    }
  }
  if (!ok) {
    ctx.reasons.add(`topology:hd44780-bus:${component.id}`);
    return;
  }
  ctx.addComponentDevice(component, {
    kindCode: CORE_KIND_CODES.hd44780,
    componentIndex,
    pins: [vdd, vss, ...bus, ctx.pin(component.kind, component.id, "rw")],
    params: icBaseParams(component),
    blob: [ctx.digitalSlots.count, ...HD44780_BUS.map(() => 0), 0, board + 1, ...pins],
  });
}

/** Classic sim-engine.ts `I2C_PINS`: the board pins a TWI target's SDA and SCL must share nets with. */
const BOARD_I2C_PINS = { sda: "a4", scl: "a5" } as const;

/**
 * The BMP280 module (W4AVR-33), as classic's devices/bmp280.ts and `_routeI2cBuses` have it: a `bmp280` record
 * `[vcc, gnd]` (SDA and SCL carry no circuit on classic either) whose one driver is its 15 kohm VCC-GND supply load
 * while its IC power window holds (`Family::Part`), the address and ambient in its params, and the board link
 * `[board component + 1 ...]` in its blob: every board whose bus it is on (`busBoards`, W4AVR-34; classic puts the
 * one sensor on each, each board here keeps its own copy). Each puts the sensor on its bus and feeds it power and
 * the ambient.
 */
export function compileBmp280Kind(ctx: KindCompileContext, component: SimComponent, componentIndex: number): void {
  const declared = new Set(component.pins.map((p) => p.id));
  if (!["vcc", "gnd", "sda", "scl"].every((id) => declared.has(id))) {
    ctx.reasons.add(`topology:ic-pins:${component.id}`);
    return;
  }
  const address = Number(component.params.address ?? 0x77) & 0x7f;
  const { celsius, pascals } = bmp280Ambient(component.params);
  const vcc = ctx.pin(component.kind, component.id, "vcc");
  const gnd = ctx.pin(component.kind, component.id, "gnd");
  ctx.addComponentDevice(component, {
    kindCode: CORE_KIND_CODES.bmp280,
    componentIndex,
    pins: [vcc, gnd],
    params: [...icBaseParams(component), address, celsius, pascals],
    blob: [ctx.digitalSlots.count, ...busBoards(ctx, component)],
  });
}

/**
 * W4AVR-34: the boards whose bus a TWI target is on (classic `_routeI2cBuses`): every board, in circuit order, whose
 * A4 shares the part's SDA net and A5 its SCL net, as component index + 1; `[0]` for none.
 */
function busBoards(ctx: KindCompileContext, component: SimComponent): number[] {
  const sda = ctx.pin(component.kind, component.id, "sda");
  const scl = ctx.pin(component.kind, component.id, "scl");
  // Classic `sameNet`: both pins wired and on one net that is not the ground's.
  const on = (pin: { open: boolean; node: number }, c: SimComponent, id: string): boolean => {
    if (pin.open || pin.node === 0 || !c.pins.some((p) => p.id === id)) return false;
    const p = ctx.pin(c.kind, c.id, id);
    return !p.open && p.node === pin.node;
  };
  const boards: number[] = [];
  ctx.circuit.components.forEach((c, index) => {
    if (BOARD_KINDS.has(c.kind) && on(sda, c, BOARD_I2C_PINS.sda) && on(scl, c, BOARD_I2C_PINS.scl)) boards.push(index + 1);
  });
  return boards.length > 0 ? boards : [0];
}

/**
 * The SSD1306 OLED module (W4AVR-34), as classic's devices/oled.ts, sim-engine.ts's module build and
 * `_routeI2cBuses` have it: an `ssd1306` record `[vcc, gnd]` whose drivers are its supply load while its IC power
 * window holds (500 kohm asleep, 250 ohm while the panel is lit: `Family::Part` and its boards' copies of the
 * controller), the address, panel height and supply wiring in its params, and in its blob every board whose bus it
 * is on (`busBoards`). Each puts the controller on its bus and feeds it power; the app reads the panel from them
 * (CoreEngine `getDisplayState`).
 */
export function compileSsd1306Kind(ctx: KindCompileContext, component: SimComponent, componentIndex: number): void {
  const declared = new Set(component.pins.map((p) => p.id));
  if (!["vcc", "gnd", "sda", "scl"].every((id) => declared.has(id))) {
    ctx.reasons.add(`topology:ic-pins:${component.id}`);
    return;
  }
  const address = Number(component.params.address ?? 0x3c) & 0x7f;
  const height = Number(component.params.height ?? 64) === 32 ? 32 : 64;
  const externalVcc = String(component.params.supply ?? "pump") === "external" ? 1 : 0;
  ctx.addComponentDevice(component, {
    kindCode: CORE_KIND_CODES.ssd1306,
    componentIndex,
    pins: [ctx.pin(component.kind, component.id, "vcc"), ctx.pin(component.kind, component.id, "gnd")],
    params: [...icBaseParams(component), address, height, externalVcc],
    blob: [ctx.digitalSlots.count, ...busBoards(ctx, component)],
  });
}
