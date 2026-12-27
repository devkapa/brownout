/**
 * RESETAREF4 item 1 (release blocker 71): the `bootloader_not_run` warning only when it matters. With no bootloader
 * image registered for the board's kind (`setMcuBootloader`), a reset that would have run the bootloader starts the
 * sketch directly (BOOTRST unprogrammed, Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016 Table 31-6 p.349). The
 * warning is raised once per run, at the first such reset's time: a watchdog reset or an external reset's release.
 * A run with no reset raises nothing (power-on runs no bootloader either way, blocker 68); with an image registered
 * nothing is raised. The board's debug snapshot carries the same fact for hosts (`bootloaderSkippedAt`, absent while
 * there is none).
 * References (closed forms from the datasheet):
 * - Watchdog: WDE set, WDP 0: a system reset 2K (2048) watchdog oscillator cycles later (Table 15-2 p.81) at the
 *   typical 128 kHz (13.7 p.55, 15.8.2 p.76): 2048 x 125 = 256,000 CPU cycles at 16 MHz. After it WDRF holds WDE set
 *   (15.9.2 p.81), so with no bootloader to clear it the sketch keeps resetting (the warning's second sentence).
 * - The sketch's cycle 0 comes the Table 13-4 p.52 start-up after a reset (66.024875 ms on the board's fuses, as in
 *   reset-rc.test.ts and reset-aref.test.ts).
 * - External reset: RESET driven by an ideal source, so the hold and the release are the source's steps
 *   (Figures 34-28/34-29 p.418 thresholds crossed at once).
 * Not classic's (classic runs no bootloader and raises nothing): no classic comparison.
 */
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import * as mcu from "../../src/sim/engine/mcu.js";
import "../setup/register-mcu-modules.js";
import { AVR_BOOTLOADER_IMAGE, needsImage } from "../setup/avr-bootloader-image.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

function intelHex(words: number[]): string {
  const bytes = words.flatMap((word) => [word & 0xff, (word >> 8) & 0xff]);
  const lines: string[] = [];
  for (let at = 0; at < bytes.length; at += 16) {
    const data = bytes.slice(at, at + 16);
    const record = [data.length, (at >> 8) & 0xff, at & 0xff, 0x00, ...data];
    const checksum = -record.reduce((sum, b) => sum + b, 0) & 0xff;
    lines.push(":" + [...record, checksum].map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(""));
  }
  lines.push(":00000001FF");
  return lines.join("\n");
}

/** sbi DDRB,4; sbi PORTB,4; rjmp . : D12 high, no reset ever. */
const D12_HIGH = [0x9a24, 0x9a2c, 0xcfff];
/** sbi DDRB,4; sbi PORTB,4; ldi r16,0x08; sts WDTCSR,r16 (WDE, WDP 0: 16 ms); rjmp . : D12 high until each reset. */
const WDT_LOOP = [0x9a24, 0x9a2c, 0xe008, 0x9300, 0x0060, 0xcfff];
/** WDE is written by the sts's second cycle: cycle 6 (2 + 2 + 1 + 2 - 1) of the sketch. */
const WDE_AT_CYCLE = 6;
const WDT_RESET_CYCLES = 2048 * 125;
const START_UP_S = 66.024875e-3;
const CLOCK_HZ = 16e6;
const FIRST_WDT_RESET_S = START_UP_S + (WDE_AT_CYCLE + WDT_RESET_CYCLES) / CLOCK_HZ;

type Kind = "arduino_uno" | "arduino_nano";
function board(kind: Kind, words: number[], withReset: boolean): SimCircuit {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  if (kind === "arduino_nano") pins.push({ id: "a6" }, { id: "a7" });
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    { id: "U1", kind, pins, params: { vcc: 5, hex: intelHex(words), usb_power: 0 } } as Component,
    part("rd", "resistor", ["a", "b"], { resistance: 10000 }),
  ];
  const wires = [w("U1", "5v", "vcc", "pos"), w("U1", "gnd", "vcc", "neg"), w("rd", "a", "U1", "d12"), w("rd", "b", "vcc", "neg")];
  if (withReset) {
    comps.push(part("vr", "voltage_source", ["pos", "neg"], { voltage: 5 }));
    wires.push(w("vr", "pos", "U1", "reset"), w("vr", "neg", "vcc", "neg"));
  }
  return { components: comps, wires };
}
const loadI = (e: CoreEngine): number => Math.abs(e.getElementI()["rd"] ?? 0);
const DRIVEN_A = 0.4e-3;
const notices = (e: CoreEngine) => Object.values(e.getWarnings()).filter((x) => x.componentId === "U1" && x.code === "bootloader_not_run");
// The debug snapshot's report, read loosely so this file runs (red) on a base without it.
const skippedAt = (e: CoreEngine): unknown => (e.mcuDebugSnapshot("U1") as { bootloaderSkippedAt?: unknown } | null)?.bootloaderSkippedAt;
// `setMcuBootloader` through the module namespace, as reset-aref.test.ts.
const register = (kind: string, image: Uint8Array | null): void => (mcu as { setMcuBootloader?: (k: string, i: Uint8Array | null) => void }).setMcuBootloader?.(kind, image);

beforeAll(async () => {
  await initCore();
});

describe("RESETAREF4 item 1: bootloader_not_run only at a reset that skipped the bootloader", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}, no image: a sketch that never resets raises nothing, at load or after 0.2 s`, () => {
      register(kind, null);
      const e = new CoreEngine();
      e.load(board(kind, D12_HIGH, false));
      expect(notices(e), "at load").toHaveLength(0);
      e.advance(0.2);
      expect(loadI(e), "the sketch runs").toBeGreaterThan(DRIVEN_A);
      expect(notices(e), "after 0.2 s").toHaveLength(0);
      expect(skippedAt(e), "the report: none").toBeUndefined();
    });

    it(`${kind}, no image: a watchdog-reset sketch raises it once, at the first reset (256,000 cycles after WDE), not at load`, () => {
      register(kind, null);
      const e = new CoreEngine();
      e.load(board(kind, WDT_LOOP, false));
      expect(e.takeNewWarnings().filter((x) => x.code === "bootloader_not_run"), "at load").toHaveLength(0);
      e.advance(FIRST_WDT_RESET_S - 20e-6);
      expect(loadI(e), "before the reset: D12 driven").toBeGreaterThan(DRIVEN_A);
      expect(e.takeNewWarnings().filter((x) => x.code === "bootloader_not_run"), "before the first reset").toHaveLength(0);
      expect(skippedAt(e), "the report before the reset").toBeUndefined();
      e.advance(FIRST_WDT_RESET_S + 20e-6);
      expect(loadI(e), "reset: D12 an input").toBeLessThan(1e-9);
      const first = e.takeNewWarnings().filter((x) => x.code === "bootloader_not_run");
      expect(first, "announced once, at the reset").toHaveLength(1);
      expect(first[0]!.componentId).toBe("U1");
      expect(Math.abs(first[0]!.since - FIRST_WDT_RESET_S), "since: the reset's time").toBeLessThan(1e-6);
      expect(first[0]!.message).toMatch(/no bootloader image/);
      expect(first[0]!.message).toMatch(/keep resetting/);
      // WDRF forces WDE (15.9.2): with no bootloader the sketch resets every start-up + 16 ms; still one warning.
      e.advance(0.4);
      expect(loadI(e) > DRIVEN_A || loadI(e) < 1e-9).toBe(true);
      expect(e.takeNewWarnings().filter((x) => x.code === "bootloader_not_run"), "not again at later resets").toHaveLength(0);
      expect(notices(e)).toHaveLength(1);
      expect(Math.abs((notices(e)[0]!.since) - FIRST_WDT_RESET_S), "since unchanged").toBeLessThan(1e-6);
      expect(Math.abs(Number(skippedAt(e)) - FIRST_WDT_RESET_S), "the report: the first reset's time").toBeLessThan(1e-6);
    });

    it(`${kind}, no image: an external reset raises it once, at the release (not at the hold)`, () => {
      register(kind, null);
      const e = new CoreEngine();
      e.load(board(kind, D12_HIGH, true));
      e.advance(0.1);
      expect(notices(e), "running, never reset").toHaveLength(0);
      e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
      e.advance(0.15);
      expect(loadI(e), "held").toBeLessThan(1e-9);
      expect(notices(e), "held: the bootloader would run only at the release").toHaveLength(0);
      e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
      e.advance(0.2);
      const n = notices(e);
      expect(n, "once, at the release").toHaveLength(1);
      expect(Math.abs(n[0]!.since - 0.15), "since: the release").toBeLessThan(5e-6);
      expect(Math.abs(Number(skippedAt(e)) - 0.15), "the report: the release").toBeLessThan(5e-6);
      e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
      e.advance(0.25);
      e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
      e.advance(0.3);
      expect(notices(e), "a second external reset: still one").toHaveLength(1);
      expect(Math.abs(notices(e)[0]!.since - 0.15)).toBeLessThan(5e-6);
    });

    it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}, image registered: neither a watchdog reset nor an external reset raises it`), () => {
      register(kind, AVR_BOOTLOADER_IMAGE);
      try {
        const wdt = new CoreEngine();
        wdt.load(board(kind, WDT_LOOP, false));
        wdt.advance(0.3);
        expect(notices(wdt), "watchdog resets through the image").toHaveLength(0);
        expect(skippedAt(wdt)).toBeUndefined();
        const ext = new CoreEngine();
        ext.load(board(kind, D12_HIGH, true));
        ext.advance(0.1);
        ext.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
        ext.advance(0.15);
        ext.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
        ext.advance(0.3);
        expect(notices(ext), "external reset through the image").toHaveLength(0);
        expect(skippedAt(ext)).toBeUndefined();
      } finally {
        register(kind, null);
      }
    });
  }
});
