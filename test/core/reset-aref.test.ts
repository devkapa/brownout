/**
 * RESETAREF (release blockers 66 and 71): the Uno's and Nano's AREF and RESET pins reach the ATmega328P.
 * Datasheet: Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016 (devolt ship-logs/resetaref/NOTES.md has every figure).
 * - AREF: with REFS1:0 = 00 the ADC converts against the voltage on AREF (28.5.2 p.311, Table 28-3 p.317:
 *   "AREF, Internal Vref turned off"), ADC = VIN x 1024 / VREF (28.7 p.313). AREF loads its net with RREF 50 kohm
 *   (Table 32-11 p.374, typical).
 * - RESET: a low level holds the chip in reset (15.4 p.74), its pins tri-stated; the chip then draws the reset supply
 *   current, 2.02 mA at 5.0 V / 16 MHz (Figure 34-46 p.426, excluding the pull-up; read off in SLEEP4 NOTES) in place of
 *   the active 9.67 mA (Figure 34-2 p.404), and the pull-up (Figure 34-20 p.414: 104-112 uA at 0 V, 5 V) feeds whatever
 *   holds RESET low. On release the delay counter runs the start-up (Table 13-4 p.52, low fuse 0xFF: 16K CK + 14 CK +
 *   65 ms), MCUSR.EXTRF is set (15.9.1 p.79), and the chip starts at its reset vector (RESETAREF2): with a bootloader
 *   image registered (`setMcuBootloader`, arduino:avr 1.8.7's optiboot read at test time, test/setup/
 *   avr-bootloader-image.ts) the image's own code runs from the boot section; it flashes D13, waits about a second for
 *   an upload, and its watchdog then resets the chip into the sketch (core/src/mcu/avr/boot_tests.rs times it to the
 *   cycle, the numbers used here). With none the sketch starts at word 0 right after the start-up, as an ATmega328P
 *   with BOOTRST unprogrammed, and the release raises the `bootloader_not_run` warning (RESETAREF4: at the reset).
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
  return lines.join("\n") + "\n";
}

/**
 * ADMUX = 0 (REFS 00, ADC0), ADCSRA = ADEN|ADSC|ADPS 111, wait for ADSC to clear, ADCL and ADCH to SRAM 0x100/0x101.
 * ldi r16,0; sts 0x7C,r16; ldi r16,0xC7; sts 0x7A,r16; w: lds r16,0x7A; sbrc r16,6; rjmp w; lds r17,0x78;
 * lds r18,0x79; sts 0x100,r17; sts 0x101,r18; rjmp .
 */
const ADC_EXTERNAL = [0xe000, 0x9300, 0x007c, 0xec07, 0x9300, 0x007a, 0x9100, 0x007a, 0xfd06, 0xcffc, 0x9110, 0x0078, 0x9120, 0x0079, 0x9310, 0x0100, 0x9320, 0x0101, 0xcfff];
/** sbi DDRB,4; sbi PORTB,4; rjmp . : D12 high from the sketch's first instructions. */
const D12_HIGH = [0x9a24, 0x9a2c, 0xcfff];
const START_UP_S = 66.024875e-3;
/** Figure 34-2 (active) and Figure 34-46 (reset), 5.0 V, 16 MHz, 25 C. */
const ICC_ACTIVE_A = 9.67e-3;
const ICC_RESET_A = 2.02e-3;
/** Figure 34-20 at VRESET = 0 V, VCC = 5 V: 104-112 uA over the four temperatures; the model's pull-up is 5 V over 108 uA. */
const RESET_PULLUP_A = 108e-6;
const UNO_IDLE_A = 0.045;

function pinsOf(kind: "arduino_uno" | "arduino_nano") {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  if (kind === "arduino_nano") pins.push({ id: "a6" }, { id: "a7" });
  return pins;
}

function board(kind: "arduino_uno" | "arduino_nano", words: number[], extra: Component[], wires: SimCircuit["wires"]): SimCircuit {
  return {
    components: [part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }), { id: "U1", kind, pins: pinsOf(kind), params: { vcc: 5, hex: intelHex(words), usb_power: 0 } } as Component, ...extra],
    wires: [w("U1", "5v", "vcc", "pos"), w("U1", "gnd", "vcc", "neg"), ...wires],
  };
}

describe("RESETAREF: AREF reaches the ADC (blocker 66)", () => {
  beforeAll(async () => {
    await initCore();
  });

  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: analogReference(EXTERNAL) with 2.5 V on AREF reads 1.25 V on A0 as 512`, () => {
      const c = board(
        kind,
        ADC_EXTERNAL,
        [part("vref", "voltage_source", ["pos", "neg"], { voltage: 2.5 }), part("vin", "voltage_source", ["pos", "neg"], { voltage: 1.25 })],
        [w("vref", "pos", "U1", "aref"), w("vref", "neg", "vcc", "neg"), w("vin", "pos", "U1", "a0"), w("vin", "neg", "vcc", "neg")],
      );
      const e = new CoreEngine();
      e.load(c);
      e.advance(START_UP_S + 5e-3);
      const [lo, hi] = e.readMcuData("U1", 0x100, 2)!;
      expect(lo! | (hi! << 8)).toBe(512);
      // RREF (Table 32-11, 50 kohm typical) on AREF: the reference source supplies 2.5 V / 50 kohm.
      expect(Math.abs(Math.abs(e.getElementI()["vref"]!) - 2.5 / 50e3)).toBeLessThan(1e-9);
    });
  }

  for (const [kind, idle] of [["arduino_uno", UNO_IDLE_A], ["arduino_nano", 0.02]] as const) {
    it(`${kind}: AREF and RESET unwired (the Nano's two RESET pins joined), the board draws classic's idle current in the start-up and after`, () => {
      const e = new CoreEngine();
      e.load(board(kind, D12_HIGH, [], []));
      e.advance(30e-3);
      expect(Math.abs(Math.abs(e.getElementI()["vcc"]!) - idle)).toBeLessThan(1e-9);
      e.advance(START_UP_S + 4e-3);
      expect(Math.abs(Math.abs(e.getElementI()["vcc"]!) - idle)).toBeLessThan(1e-9);
    });
  }
});

describe("RESETAREF: RESET held low holds the chip in reset (blocker 71)", () => {
  beforeAll(async () => {
    await initCore();
  });

  it("arduino_uno: held low the 5 V current drops by the active less the reset supply current, plus the pull-up's", () => {
    const at = (to: "neg" | "pos"): number => {
      const e = new CoreEngine();
      e.load(board("arduino_uno", D12_HIGH, [], [w("U1", "reset", "vcc", to)]));
      e.advance(START_UP_S + 4e-3);
      return Math.abs(e.getElementI()["vcc"]!);
    };
    const held = at("neg");
    const high = at("pos");
    expect(Math.abs(high - UNO_IDLE_A)).toBeLessThan(1e-9);
    expect(Math.abs(high - held - (ICC_ACTIVE_A - ICC_RESET_A - RESET_PULLUP_A))).toBeLessThan(1e-9);
  });

  /** D12_HIGH with a 10 kohm load on D12 and RESET driven by `vr` (5 V: released). */
  function resetCircuit(kind: "arduino_uno" | "arduino_nano"): SimCircuit {
    return board(kind, D12_HIGH, [part("vr", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("rd", "resistor", ["a", "b"], { resistance: 10000 })], [
      w("vr", "pos", "U1", "reset"),
      w("vr", "neg", "vcc", "neg"),
      w("rd", "a", "U1", "d12"),
      w("rd", "b", "vcc", "neg"),
    ]);
  }
  const loadI = (e: CoreEngine): number => Math.abs(e.getElementI()["rd"] ?? 0);
  /** The sketch drives D12 high into 10 kohm: well over 0.4 mA; tri-stated, nothing. */
  const DRIVEN_A = 0.4e-3;
  const bootWarned = (e: CoreEngine): boolean => Object.values(e.getWarnings()).some((x) => x.componentId === "U1" && x.code === "bootloader_not_run");
  // `setMcuBootloader` through the module namespace so this file runs (red) on a base without it.
  const register = (kind: string, image: Uint8Array | null): void => (mcu as { setMcuBootloader?: (k: string, i: Uint8Array | null) => void }).setMcuBootloader?.(kind, image);

  /**
   * Held low at 0.1 s (the sketch running since the start-up), released at 0.2 s. boot_tests.rs (cycles from the
   * release's cycle 0, measured running the image): the watchdog reset at 999,435 + 5 x 999,424 + 2 + 128 x 1024 x 125
   * = 22,380,557, then the reset's start-up, the image's 26-cycle path after a watchdog reset, and the sketch's 2
   * cycles to D12. Each instant is checked 20 us either side.
   */
  const RELEASE_S = 0.2;
  const IMAGE_D12_S = RELEASE_S + START_UP_S + (22_380_557 + 26 + 2) / 16e6 + START_UP_S;
  const BARE_D12_S = RELEASE_S + START_UP_S + 2 / 16e6;

  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: held low D12 is tri-stated and the sketch stops; released with no bootloader, the sketch starts right after the start-up and the run says so`, () => {
      register(kind, null);
      const e = new CoreEngine();
      e.load(resetCircuit(kind));
      // RESETAREF4: raised at the release (the reset that skipped the bootloader), not at load.
      expect(bootWarned(e), "no bootloader_not_run before any reset").toBe(false);
      e.advance(0.1);
      expect(loadI(e)).toBeGreaterThan(DRIVEN_A);
      expect(e.setParams([{ componentId: "vr", params: { voltage: 0 } }])).toBe(true);
      e.advance(0.15);
      expect(loadI(e), "held: D12 an input").toBeLessThan(1e-9);
      e.advance(RELEASE_S);
      expect(loadI(e), "still held").toBeLessThan(1e-9);
      expect(e.setParams([{ componentId: "vr", params: { voltage: 5 } }])).toBe(true);
      e.advance(BARE_D12_S - 20e-6);
      expect(loadI(e), "still in the start-up").toBeLessThan(1e-9);
      e.advance(BARE_D12_S + 20e-6);
      expect(loadI(e), "the sketch's first instructions").toBeGreaterThan(DRIVEN_A);
      expect(bootWarned(e), "bootloader_not_run after the release").toBe(true);
    });

    it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}: released with the bootloader registered, the image's external-reset path runs, then the sketch (timed against the image)`), () => {
      register(kind, AVR_BOOTLOADER_IMAGE);
      try {
        const e = new CoreEngine();
        e.load(resetCircuit(kind));
        expect(bootWarned(e), "no bootloader_not_run with an image").toBe(false);
        e.advance(0.1);
        expect(loadI(e)).toBeGreaterThan(DRIVEN_A);
        expect(e.setParams([{ componentId: "vr", params: { voltage: 0 } }])).toBe(true);
        e.advance(0.15);
        expect(loadI(e), "held: D12 an input").toBeLessThan(1e-9);
        e.advance(RELEASE_S);
        expect(loadI(e), "still held").toBeLessThan(1e-9);
        expect(e.setParams([{ componentId: "vr", params: { voltage: 5 } }])).toBe(true);
        const slide = kind === "arduino_nano" ? 768 / 16e6 : 0;
        // The Nano runs its 768 erased boot-section words before the image, on each of the two passes.
        const d12 = IMAGE_D12_S + 2 * slide;
        e.advance(BARE_D12_S + 1e-3);
        expect(loadI(e), "no sketch straight after the start-up").toBeLessThan(1e-9);
        e.advance(d12 - 20e-6);
        expect(loadI(e), "the bootloader still waiting").toBeLessThan(1e-9);
        e.advance(d12 + 20e-6);
        expect(loadI(e), "the sketch after the watchdog reset").toBeGreaterThan(DRIVEN_A);
      } finally {
        register(kind, null);
      }
    });
  }
});
