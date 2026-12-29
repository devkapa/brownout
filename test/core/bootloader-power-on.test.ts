/**
 * BOOTPOR (release blocker 68): power-on and brown-out resets run the registered bootloader image from the boot reset
 * address, as watchdog and external resets do (Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016 Table 31-6 p.349,
 * Table 30-7 p.343), with MCUSR.PORF or BORF (15.9.1 p.79). With none registered they start the sketch at word 0,
 * raise nothing and are reported by `mcuPowerOnBootloaderSkippedAt`.
 * References:
 * - arduino:avr 1.8.7's optiboot_atmega328.hex, read at test time (never copied): 26 cycles from the end of the
 *   start-up delay to the sketch's first instruction on the Uno (measured by running it, and SLEEP2's hand count of
 *   its instructions), 768 more on the Nano (its boot reset address is 768 erased words lower, one cycle each). It
 *   clears MCUSR whichever of PORF and BORF is set.
 * - A probe image written here (in r16,MCUSR; out GPIOR0,r16; out MCUSR,r1; jmp 0) reads the flags the chip set:
 *   1 + 1 + 1 + 3 = 6 cycles (AVR Instruction Set Manual).
 * - VPOT falling 1.0 V typical (Table 32-7 p.370): a supply taken to 0 V powers on again, one held at 2 V browns out.
 * Classic (avr8js) runs no bootloader, so it is no reference here.
 */
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import { setMcuBootloader } from "../../src/sim/engine/mcu.js";
import "../setup/register-mcu-modules.js";
import { AVR_BOOTLOADER_IMAGE, needsImage } from "../setup/avr-bootloader-image.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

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

/** sbi DDRB,4; sbi PORTB,4; rjmp . : D12 high. */
const SKETCH = [0x9a24, 0x9a2c, 0xcfff];
/** in r16,MCUSR; out GPIOR0,r16; out MCUSR,r1; jmp 0, at the image's byte address 0x7E00. */
const PROBE = new TextEncoder().encode(intelHex([0xb704, 0xbb0e, 0xbe14, 0x940c, 0x0000], 0x7e00));
const PROBE_CYCLES = 6;
const IMAGE_CYCLES = 26;
/** Words 0x3C00-0x3EFF, erased, one cycle each. */
const NANO_SLIDE = 0x3f00 - 0x3c00;
const START_UP_S = 66.024875e-3;
const MCUSR = 0x54;
const GPIOR0 = 0x3e;
const PORF = 1;
const BORF = 4;

type Kind = "arduino_uno" | "arduino_nano";
function board(kind: Kind, vcc = 5): SimCircuit {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  if (kind === "arduino_nano") pins.push({ id: "a6" }, { id: "a7" });
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: vcc }),
    { id: "U1", kind, pins, params: { vcc: 5, hex: intelHex(SKETCH), usb_power: 0 } } as Component,
    part("rd", "resistor", ["a", "b"], { resistance: 10000 }),
  ];
  return { components: comps, wires: [w("U1", "5v", "vcc", "pos"), w("U1", "gnd", "vcc", "neg"), w("rd", "a", "U1", "d12"), w("rd", "b", "vcc", "neg")] };
}

const byte = (e: CoreEngine, address: number): number => e.readMcuData("U1", address, 1)![0]!;
const notices = (e: CoreEngine) => Object.values(e.getWarnings()).filter((x) => x.code === "bootloader_not_run");
// Read loosely so this file runs (red) on a base without the report.
const powerSkip = (e: CoreEngine): number | undefined => (e as { mcuPowerOnBootloaderSkippedAt?: (id: string) => number | undefined }).mcuPowerOnBootloaderSkippedAt?.("U1");
const volts = (e: CoreEngine, v: number): void => { e.setParams([{ componentId: "vcc", params: { voltage: v } }]); };
/** Cycles from the end of the start-up delay to the sketch's first instruction: the board pauses there (breakpoint 0). */
function entryCycles(e: CoreEngine, until: number): number {
  e.advance(until);
  expect(e.pausedMcus().U1, "paused at the sketch's first instruction").toBe(0);
  return e.mcuDebugSnapshot("U1")!.cycles;
}

/** Load, stop at the sketch's entry, run on; then an outage to `low` volts and back, and stop at the entry again. */
function powerOnThenOutage(kind: Kind, low: number, read: (e: CoreEngine) => number): { cycles: number[]; flags: number[]; e: CoreEngine } {
  const e = new CoreEngine();
  e.load(board(kind));
  e.setMcuBreakpoints("U1", [0]);
  const first = entryCycles(e, 0.08);
  const flag1 = read(e);
  e.resumeMcu("U1");
  e.advance(0.1);
  volts(e, low);
  e.advance(0.12);
  volts(e, 5);
  const second = entryCycles(e, 0.2);
  return { cycles: [first, second], flags: [flag1, read(e)], e };
}

beforeAll(async () => {
  await initCore();
});

describe("BOOTPOR: power-on and brown-out run the registered bootloader", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    const slide = kind === "arduino_nano" ? NANO_SLIDE : 0;

    it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}: power-on and a brown-out release start the sketch after the image's cycles, MCUSR as it leaves it`), () => {
      setMcuBootloader(kind, AVR_BOOTLOADER_IMAGE);
      try {
        const got = powerOnThenOutage(kind, 2, (e) => byte(e, MCUSR));
        expect(got.cycles).toEqual([slide + IMAGE_CYCLES, slide + IMAGE_CYCLES]);
        expect(got.flags, "cleared by the image").toEqual([0, 0]);
        expect(notices(got.e)).toHaveLength(0);
        expect(powerSkip(got.e)).toBeUndefined();
      } finally {
        setMcuBootloader(kind, null);
      }
    });

    it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}: D12 rises the start-up delay plus the image's cycles after power-on`), () => {
      setMcuBootloader(kind, AVR_BOOTLOADER_IMAGE);
      try {
        const e = new CoreEngine();
        e.load(board(kind));
        // sbi DDRB,4; sbi PORTB,4: the pin goes high 4 cycles after the sketch starts.
        const rise = START_UP_S + (slide + IMAGE_CYCLES + 4) / 16e6;
        e.advance(rise - 0.5e-6);
        expect(Math.abs(e.getElementI()["rd"] ?? 0), "before").toBeLessThan(1e-9);
        e.advance(rise + 0.5e-6);
        expect(Math.abs(e.getElementI()["rd"] ?? 0), "after").toBeGreaterThan(0.4e-3);
      } finally {
        setMcuBootloader(kind, null);
      }
    });

    for (const [name, low, flag] of [["brown-out (2 V)", 2, BORF], ["power-on (0 V)", 0, PORF]] as const) {
      it(`${kind}: MCUSR is PORF at the load's power-on, ${flag === BORF ? "BORF" : "PORF"} after a ${name} (probe image)`, () => {
        setMcuBootloader(kind, PROBE);
        try {
          const got = powerOnThenOutage(kind, low, (e) => byte(e, GPIOR0));
          expect(got.cycles).toEqual([slide + PROBE_CYCLES, slide + PROBE_CYCLES]);
          expect(got.flags).toEqual([PORF, flag]);
        } finally {
          setMcuBootloader(kind, null);
        }
      });
    }

    it(`${kind}: a board unpowered at load powers on (PORF) when the supply comes`, () => {
      setMcuBootloader(kind, PROBE);
      try {
        const e = new CoreEngine();
        e.load(board(kind, 2));
        e.setMcuBreakpoints("U1", [0]);
        e.advance(0.05);
        volts(e, 5);
        expect(entryCycles(e, 0.15)).toBe(slide + PROBE_CYCLES);
        expect(byte(e, GPIOR0)).toBe(PORF);
      } finally {
        setMcuBootloader(kind, null);
      }
    });

    it(`${kind}, no image: the sketch starts at the start-up delay, no warning, the power-on reported`, () => {
      setMcuBootloader(kind, null);
      const got = powerOnThenOutage(kind, 2, (e) => byte(e, MCUSR));
      expect(got.cycles).toEqual([0, 0]);
      expect(got.flags).toEqual([0, 0]);
      expect(notices(got.e)).toHaveLength(0);
      expect(got.e.takeNewWarnings().filter((x) => x.code === "bootloader_not_run")).toHaveLength(0);
      expect(got.e.mcuDebugSnapshot("U1"), "the snapshot keeps classic's shape").not.toHaveProperty("bootloaderSkippedAt");
      expect(powerSkip(got.e), "the run's first: the load's power-on").toBe(0);
    });

    it(`${kind}, no image, unpowered at load: reported at the time the supply comes`, () => {
      setMcuBootloader(kind, null);
      const e = new CoreEngine();
      e.load(board(kind, 0));
      e.advance(0.05);
      expect(powerSkip(e), "never powered").toBeUndefined();
      volts(e, 5);
      e.advance(0.2);
      expect(powerSkip(e)).toBeCloseTo(0.05, 6);
    });
  }
});
