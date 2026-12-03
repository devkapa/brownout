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
 * (an internal node `m` between them, topology.ts), and every board has its
 * idle load `_stampBoardIdleLoad`: a resistor `5v`-`gnd` of
 * `max(0.01, vcc / idleCurrent)` while `idleCurrent > 0`. The Nano's USB path
 * (host R into VUSB, then a Schottky into `5v`) needs a second internal node
 * and a junction record; it is declined until that lands.
 */

import { parseIntelHex } from "../../sim/engine/arduino.js";
import { CORE_KIND_CODES } from "../kinds.js";
import type { ProgramPinInput } from "../format.js";
import type { KindCompileContext, SimComponent } from "./seam.js";
import { deadBandHashPrefix, openPinHashPrefix } from "./topology.js";

export const BOARD_KINDS: ReadonlySet<string> = new Set(["arduino_uno", "arduino_nano"]);

/** Classic MCU_BOARD_IDLE_CURRENT_A. */
const IDLE_CURRENT_A: Readonly<Record<string, number>> = { arduino_uno: 0.045, arduino_nano: 0.02 };
/** Classic unoUsbPathResistance(false): host 0.2 + polyfuse 0.15 + FET 0.07 ohm. */
const UNO_USB_PATH_R = 0.2 + 0.15 + 0.07;
/** The ATmega328P's flash in program words (the record's cap). */
const BOARD_FLASH_WORDS = 16384;

const DIGITAL = Array.from({ length: 14 }, (_, i) => `d${i}`);
const ANALOG = Array.from({ length: 6 }, (_, i) => `a${i}`);

/** The board's logic pins in record order. */
export function boardLogicPins(kind: string): string[] {
  return kind === "arduino_nano" ? [...DIGITAL, ...ANALOG, "a6", "a7"] : [...DIGITAL, ...ANALOG];
}

/** Whether `component` owns the internal USB node (topology.ts): a USB-powered Uno. */
export function boardHasUsbNode(component: SimComponent): boolean {
  return component.kind === "arduino_uno" && Number(component.params.usb_power ?? 1) !== 0;
}

function usbNodePin(node: number, componentId: string): ProgramPinInput {
  return { node, open: false, openHigh: false, openHash: openPinHashPrefix(componentId, "\u0000usb"), deadHash: deadBandHashPrefix(componentId, "\u0000usb") };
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
  if (kind === "arduino_nano" && usb) {
    ctx.reasons.add(`unsupported:${component.id}:nano-usb-supply`);
    return;
  }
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
    const mPin = usbNodePin(m, component.id);
    ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.voltage_source, componentIndex, pins: [mPin, gnd], params: [vcc] });
    ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.resistor, componentIndex, pins: [mPin, v5], params: [UNO_USB_PATH_R] });
  }
  if (idle > 0) {
    ctx.addComponentDevice(component, { kindCode: CORE_KIND_CODES.resistor, componentIndex, pins: [v5, gnd], params: [Math.max(0.01, vcc / idle)] });
  }
}
