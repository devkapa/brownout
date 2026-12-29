/**
 * SRAMKEEP: SRAM through the Uno's and Nano's resets, through the wasm host (`CoreEngine`).
 * References:
 * - Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016 15.1 p.72: "During reset, all I/O Registers are set to their
 *   initial values": SRAM is not among them, for any of the four reset sources of 15.2 p.72. A reset that keeps the
 *   supply (RESET low, 15.4 p.74; the watchdog, 15.7; the button's external reset and the upload's watchdog reset,
 *   RESETCAUSE) leaves SRAM as it stood, and so does a brown-out, whose supply stays above VPOT: MCUSR's flags survive
 *   it, only a power-on reset clears them (15.9.1 p.79). A supply lost to VPOT (1.0 V falling, Table 32-7 p.370) is
 *   a power-on reset, after which the datasheet gives SRAM no value; the core starts its data space zero-filled.
 * - The sketch, test/sim/engine/__fixtures__/sram_keep.ino (arduino-cli 1.4.1, arduino:avr 1.8.7, avr-gcc
 *   7.3.0-atmel3.6.1-arduino7, built for the Uno): a boot counter and a magic word in `.noinit`, which avr-libc's
 *   start-up neither copies (.data) nor clears (.bss); it prints "boot <count> mcusr=<MCUSR>" each boot, the count
 *   starting over when the magic word is missing. A 'w' on its serial input raises a watchdog system reset.
 * - arduino:avr 1.8.7's optiboot_atmega328.hex, read at test time (never copied): its code writes SRAM only through
 *   its stack and, while programming, its page buffer; no upload is streamed here.
 * The MCUSR each boot prints says which reset ran (15.9.1: EXTRF 2, WDRF 8; with the image, optiboot clears it).
 * Classic (avr8js) rebuilds its CPU on every reset, data space zero-filled, and has no watchdog or bootloader: it is
 * no reference here (the last test records what it prints).
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import { setMcuBootloader } from "../../src/sim/engine/mcu.js";
import "../setup/register-mcu-modules.js";
import { AVR_BOOTLOADER_IMAGE, needsImage } from "../setup/avr-bootloader-image.js";

type Component = SimCircuit["components"][number];
type Kind = "arduino_uno" | "arduino_nano";
type Cause = "none" | "button" | "upload" | "watchdog" | "reset-pin" | "brown-out" | "power-on";
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/sram_keep.hex"), "utf8");
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

function board(kind: Kind, resetPin: boolean): SimCircuit {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  if (kind === "arduino_nano") pins.push({ id: "a6" }, { id: "a7" });
  if (resetPin) pins.push({ id: "aref" }, { id: "reset" });
  const comps: Component[] = [part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }), { id: "U1", kind, pins, params: { vcc: 5, hex: HEX, usb_power: 0 } } as Component];
  const wires = [w("U1", "5v", "vcc", "pos"), w("U1", "gnd", "vcc", "neg")];
  if (resetPin) {
    comps.push(part("vr", "voltage_source", ["pos", "neg"], { voltage: 5 }));
    wires.push(w("vr", "pos", "U1", "reset"), w("vr", "neg", "vcc", "neg"));
  }
  return { components: comps, wires };
}

const T_CAUSE = 0.2;
const T_BACK = 0.25;
/** Past the second boot: the start-up is 66 ms; the button's run through the image ends in its 1 s watchdog reset. */
const T_END = 1.9;

/** The "boot" lines the sketch prints over the run, `cause` at 0.2 s. */
function bootLines(kind: Kind, cause: Cause): string[] {
  const e = new CoreEngine();
  e.load(board(kind, cause === "reset-pin"));
  let serial = "";
  const to = (t: number): void => {
    e.advance(t);
    serial += e.drainSerialOutput().U1 ?? "";
  };
  const set = (id: string, voltage: number): void => {
    e.setParams([{ componentId: id, params: { voltage } }]);
  };
  to(T_CAUSE);
  switch (cause) {
    case "none":
      e.resetArduino("U1");
      break;
    case "button":
    case "upload":
      e.resetArduino("U1", cause);
      break;
    case "watchdog":
      e.writeSerialInput("U1", "w");
      break;
    case "reset-pin":
      set("vr", 0);
      to(T_BACK);
      set("vr", 5);
      break;
    case "brown-out":
    case "power-on":
      set("vcc", cause === "brown-out" ? 2 : 0);
      to(T_BACK);
      set("vcc", 5);
      break;
  }
  to(T_END);
  e.dispose();
  return serial.split(/\r?\n/).filter((l) => l.startsWith("boot"));
}

beforeAll(async () => {
  await initCore();
});

/** Per cause: the second boot's line with no image, then with the image (optiboot clears MCUSR before the sketch). */
const KEPT: [Cause, string, string][] = [
  ["none", "boot 2 mcusr=0", "boot 2 mcusr=0"],
  ["button", "boot 2 mcusr=0", "boot 2 mcusr=0"],
  ["upload", "boot 2 mcusr=0", "boot 2 mcusr=0"],
  ["watchdog", "boot 2 mcusr=8", "boot 2 mcusr=0"],
  ["reset-pin", "boot 2 mcusr=2", "boot 2 mcusr=0"],
  ["brown-out", "boot 2 mcusr=0", "boot 2 mcusr=0"],
];

describe("SRAMKEEP: .noinit through the Uno's and Nano's resets", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    for (const [cause, bare] of KEPT) {
      it(`${kind}: '${cause}' with no bootloader keeps SRAM`, () => {
        setMcuBootloader(kind, null);
        expect(bootLines(kind, cause)).toEqual(["boot 1 mcusr=0", bare]);
      }, 60_000);
    }
    for (const [cause, , image] of KEPT) {
      it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}: '${cause}' through the image keeps SRAM`), () => {
        setMcuBootloader(kind, AVR_BOOTLOADER_IMAGE);
        try {
          expect(bootLines(kind, cause)).toEqual(["boot 1 mcusr=0", image]);
        } finally {
          setMcuBootloader(kind, null);
        }
      }, 60_000);
    }
    it(`${kind}: a power-on reset (supply to 0 V) starts the count over, with and without the image`, () => {
      setMcuBootloader(kind, null);
      expect(bootLines(kind, "power-on")).toEqual(["boot 1 mcusr=0", "boot 1 mcusr=0"]);
      if (!AVR_BOOTLOADER_IMAGE) return;
      setMcuBootloader(kind, AVR_BOOTLOADER_IMAGE);
      try {
        expect(bootLines(kind, "power-on")).toEqual(["boot 1 mcusr=0", "boot 1 mcusr=0"]);
      } finally {
        setMcuBootloader(kind, null);
      }
    }, 60_000);
  }

  it("classic (recorded, not a reference): its reset rebuilds avr8js's CPU, so the count starts over", () => {
    const e = new SimEngine();
    e.load(board("arduino_uno", false));
    let serial = "";
    const H = 1e-3;
    for (let t = 0; t < T_CAUSE; t += H) e.step(H);
    serial += e.drainSerialOutput().U1 ?? "";
    e.resetArduino("U1", "button");
    for (let t = T_CAUSE; t < 0.6; t += H) e.step(H);
    serial += e.drainSerialOutput().U1 ?? "";
    expect(serial.split(/\r?\n/).filter((l) => l.startsWith("boot"))).toEqual(["boot 1 mcusr=0", "boot 1 mcusr=0"]);
  }, 60_000);
});
