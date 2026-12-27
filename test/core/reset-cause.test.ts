/**
 * RESETCAUSE (coordinator ruling 2026-12-27): `resetArduino(id, cause)` as a real board's reset button or upload.
 * - 'button': RESET pulled low and released (Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016 15.4 p.74): MCUSR
 *   gains EXTRF (15.9.1 p.79), the start-up (Table 13-4 p.52) and the registered bootloader from the reset vector.
 * - 'upload': the watchdog reset the bootloader ends an upload with: MCUSR gains WDRF (15.9.1), the same start-up.
 * - No cause, or no image registered: the sketch at word 0, MCUSR 0, as before.
 * References:
 * - arduino:avr 1.8.7's optiboot_atmega328.hex, read at test time (never copied): the external-reset path's D13 edges
 *   and watchdog reset (core/src/mcu/avr/boot_tests.rs: measured by running it, and a hand count), 26 cycles from a
 *   watchdog reset's start-up to the sketch; the Nano first runs 768 erased words, one cycle each, on every reset.
 * - A probe image written here that keeps MCUSR (in r16,MCUSR; out GPIOR0,r16; jmp 0: 1 + 1 + 3 cycles, AVR
 *   Instruction Set Manual) reads the flags the chip set.
 * Classic (avr8js) runs no bootloader, so it is no reference here; it ignores the cause.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import { setMcuBootloader, setMcuFirmware } from "../../src/sim/engine/mcu.js";
import "../setup/register-mcu-modules.js";
import { AVR_BOOTLOADER_IMAGE, needsImage } from "../setup/avr-bootloader-image.js";

type Component = SimCircuit["components"][number];
type Kind = "arduino_uno" | "arduino_nano";
type Cause = "button" | "upload" | undefined;
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
// The argument read loosely so this file type-checks and runs (red) on a base without it.
const reset = (e: CoreEngine, cause: Cause): void => (e.resetArduino as (id: string, cause?: string) => void).call(e, "U1", cause);

function intelHex(words: number[], at = 0): string {
  const bytes = words.flatMap((word) => [word & 0xff, (word >> 8) & 0xff]);
  const lines: string[] = [];
  for (let i = 0; i < bytes.length; i += 16) {
    const data = bytes.slice(i, i + 16);
    const addr = at + i;
    const record = [data.length, (addr >> 8) & 0xff, addr & 0xff, 0x00, ...data];
    const checksum = -record.reduce((sum, b) => sum + b, 0) & 0xff;
    lines.push(":" + [...record, checksum].map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(""));
  }
  lines.push(":00000001FF");
  return lines.join("\n");
}

/** in r16,MCUSR; out GPIOR0,r16; sbi DDRB,4; sbi PORTB,4; rjmp . : D12 high. */
const SKETCH = [0xb704, 0xbb0e, 0x9a24, 0x9a2c, 0xcfff];
/** in r16,MCUSR; out GPIOR0,r16; jmp 0, at the image's byte address 0x7E00. */
const PROBE = new TextEncoder().encode(intelHex([0xb704, 0xbb0e, 0x940c, 0x0000], 0x7e00));
const PROBE_CYCLES = 5;
const GPIOR0 = 0x3e;
const PORF = 1;
const EXTRF = 2;
const WDRF = 8;
/** 16K CK + 14 CK + 65 ms at 16 MHz. */
const START_UP_CYCLES = 16_384 + 14 + 1_040_000;
const START_UP_S = START_UP_CYCLES / 16e6;
/** The image's path from a watchdog reset's start-up to the sketch. */
const IMAGE_CYCLES = 26;
/** boot_tests.rs: D13's first toggle, the step between toggles (976 Timer1 ticks) and the six of them. */
const FIRST_TOGGLE = 999_435;
const TOGGLE_STEP = 976 * 1024;
const TOGGLES = 6;
/** The kick 2 cycles after the sixth toggle, then 128K watchdog cycles of 125 CPU cycles. */
const WDT_RESET = FIRST_TOGGLE + (TOGGLES - 1) * TOGGLE_STEP + 2 + 128 * 1024 * 125;
const RESET_AT_S = 0.1;

function board(kind: Kind): SimCircuit {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  if (kind === "arduino_nano") pins.push({ id: "a6" }, { id: "a7" });
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    { id: "U1", kind, pins, params: { vcc: 5, hex: intelHex(SKETCH), usb_power: 0 } } as Component,
    part("r12", "resistor", ["a", "b"], { resistance: 10000 }),
    part("r13", "resistor", ["a", "b"], { resistance: 10000 }),
  ];
  return {
    components: comps,
    wires: [w("U1", "5v", "vcc", "pos"), w("U1", "gnd", "vcc", "neg"), w("r12", "a", "U1", "d12"), w("r12", "b", "vcc", "neg"), w("r13", "a", "U1", "d13"), w("r13", "b", "vcc", "neg")],
  };
}

const high = (e: CoreEngine, resistor: "r12" | "r13"): boolean => Math.abs(e.getElementI()[resistor]!) > 1e-4;
const mcusrSeen = (e: CoreEngine): number => e.readMcuData("U1", GPIOR0, 1)![0]!;
const notices = (e: CoreEngine) => Object.values(e.getWarnings()).filter((x) => x.code === "bootloader_not_run");

/** The sketch running for some milliseconds, then the reset, the board set to stop at the sketch's first instruction. */
function resetRunning(kind: Kind, cause: Cause): CoreEngine {
  const e = new CoreEngine();
  e.load(board(kind));
  e.advance(RESET_AT_S);
  expect(high(e, "r12"), "the sketch running before the reset").toBe(true);
  e.setMcuBreakpoints("U1", [0]);
  reset(e, cause);
  return e;
}

/** Cycles from the reset's start-up to the sketch's first instruction. */
function entry(e: CoreEngine, until: number): number {
  e.advance(until);
  expect(e.pausedMcus().U1, "paused at the sketch's first instruction").toBe(0);
  return e.mcuDebugSnapshot("U1")!.cycles;
}

const registers = (e: CoreEngine) => {
  const s = e.mcuDebugSnapshot("U1")!;
  return { sp: s.sp, sreg: s.sreg, registers: Array.from(s.registers) };
};

/** Runs on past the entry and returns the MCUSR the sketch read. */
function sketchMcusr(e: CoreEngine, until: number): number {
  e.resumeMcu("U1");
  e.setMcuBreakpoints("U1", []);
  e.advance(until);
  return mcusrSeen(e);
}

beforeAll(async () => {
  await initCore();
});

describe("RESETCAUSE: resetArduino with a cause", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    const slide = kind === "arduino_nano" ? 768 : 0;
    const after = RESET_AT_S + START_UP_S;

    for (const [cause, flag] of [["button", EXTRF], ["upload", WDRF]] as const) {
      it(`${kind}: '${cause}' starts at the boot reset address after the start-up, MCUSR old | its flag`, () => {
        setMcuBootloader(kind, PROBE);
        try {
          const e = resetRunning(kind, cause);
          e.advance(RESET_AT_S + 1e-3);
          expect(high(e, "r12"), "the pins are inputs from the reset").toBe(false);
          expect(entry(e, after + 1e-3)).toBe(slide + PROBE_CYCLES);
          // The probe leaves the power-on's PORF, so the sketch reads it with this reset's flag.
          expect(sketchMcusr(e, after + 2e-3)).toBe(PORF | flag);
          expect(notices(e)).toHaveLength(0);
        } finally {
          setMcuBootloader(kind, null);
        }
      });
    }

    it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}: 'button' with the image blinks D13 and reaches the sketch at the image's own times`), () => {
      setMcuBootloader(kind, AVR_BOOTLOADER_IMAGE);
      try {
        const e = resetRunning(kind, "button");
        const at = (cycle: number) => after + cycle / 16e6;
        for (let k = 0; k < TOGGLES; k++) {
          const edge = at(slide + FIRST_TOGGLE + k * TOGGLE_STEP);
          e.advance(edge - 20e-6);
          expect(high(e, "r13"), `before toggle ${k}`).toBe(k % 2 === 1);
          e.advance(edge + 20e-6);
          expect(high(e, "r13"), `after toggle ${k}`).toBe(k % 2 === 0);
        }
        // The watchdog reset, its start-up, then the image's path (both passes slide on the Nano).
        const cycles = slide + WDT_RESET + START_UP_CYCLES + slide + IMAGE_CYCLES;
        e.advance(at(cycles) - 20e-6);
        expect(e.pausedMcus().U1, "still in the start-up or the image").toBeUndefined();
        expect(high(e, "r12")).toBe(false);
        expect(entry(e, at(cycles) + 20e-6)).toBe(cycles);
        expect(sketchMcusr(e, at(cycles) + 1e-3), "as the image leaves it").toBe(0);
        expect(high(e, "r12")).toBe(true);
        expect(notices(e)).toHaveLength(0);
      } finally {
        setMcuBootloader(kind, null);
      }
    });

    it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}: 'upload' with the image reaches the sketch by the watchdog path, no blink, registers and MCUSR as left`), () => {
      setMcuBootloader(kind, AVR_BOOTLOADER_IMAGE);
      try {
        const e = resetRunning(kind, "upload");
        e.advance(after - 20e-6);
        expect(high(e, "r12")).toBe(false);
        expect(entry(e, after + 1e-3)).toBe(slide + IMAGE_CYCLES);
        const left = registers(e);
        expect(high(e, "r13")).toBe(false);
        expect(sketchMcusr(e, after + 2e-3)).toBe(0);
        // The button's run ends with the same watchdog path: the same registers.
        const button = resetRunning(kind, "button");
        entry(button, 3);
        expect(left).toEqual(registers(button));
      } finally {
        setMcuBootloader(kind, null);
      }
    });

    it(`${kind}: with no image a cause starts the sketch as without one, MCUSR 0; only the caused reset is reported as running no bootloader`, () => {
      setMcuBootloader(kind, null);
      const seen: unknown[] = [];
      for (const cause of [undefined, "button", "upload"] as const) {
        const e = resetRunning(kind, cause);
        expect(entry(e, after + 1e-3), `${cause}`).toBe(0);
        seen.push(registers(e));
        expect(sketchMcusr(e, after + 2e-3), `${cause}`).toBe(0);
        expect(notices(e), `${cause}`).toHaveLength(cause === undefined ? 0 : 1);
      }
      expect(seen[1]).toEqual(seen[0]);
      expect(seen[2]).toEqual(seen[0]);
    });

    it(`${kind}: without a cause an image changes nothing: the sketch at word 0, MCUSR 0, no notice`, () => {
      setMcuBootloader(kind, PROBE);
      try {
        const e = resetRunning(kind, undefined);
        expect(entry(e, after + 1e-3)).toBe(0);
        expect(sketchMcusr(e, after + 2e-3)).toBe(0);
        expect(notices(e)).toHaveLength(0);
      } finally {
        setMcuBootloader(kind, null);
      }
    });
  }

  it("the Pico: a cause changes nothing", () => {
    setMcuFirmware("raspberry_pi_pico", new Uint8Array(readFileSync(join(__dirname, "../fixtures/firmware/pico-micropython.uf2"))));
    const pins = ["3v3", "gnd", ...Array.from({ length: 23 }, (_, i) => `gp${i}`), "gp25", "gp26", "gp27", "gp28"];
    const circuit: SimCircuit = {
      components: [
        part("U1", "raspberry_pi_pico", pins, { vcc: 3.3, usb_power: 1, script: "from machine import Pin\nPin(25, Pin.OUT).value(1)\nprint('h' + 'i')\n" }),
        part("G", "ground", ["gnd"]),
        part("RL", "resistor", ["a", "b"], { resistance: 1000 }),
      ],
      wires: [w("U1", "gnd", "G", "gnd"), w("U1", "gp25", "RL", "a"), w("RL", "b", "G", "gnd")],
    };
    const runs = ([undefined, "button", "upload"] as const).map((cause) => {
      const e = new CoreEngine();
      e.load(circuit, undefined, { stepS: 1e-4 });
      e.advance(0.5);
      reset(e, cause);
      e.advance(1.0);
      const run = { serial: e.drainSerialOutput()["U1"], pads: e.picoPadStates()["U1"], i: e.getElementI()["RL"] };
      e.dispose();
      return run;
    });
    expect(runs[0]!.serial).toContain("OKhi");
    expect(runs[1]).toEqual(runs[0]);
    expect(runs[2]).toEqual(runs[0]);
  }, 120_000);
});
