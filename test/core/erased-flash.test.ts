/**
 * Release blocker 59: the flash a sketch's hex does not cover is erased, 0xFFFF (an unprogrammed ATmega328P flash
 * word), not 0x0000 (NOP). The AVR Instruction Set Manual (DS40002198B) defines no instruction 0xFFFF (SBRS, p.124,
 * is 1111 111r rrrr 0bbb); the core runs it as PC + 1 in one cycle (core/src/mcu/avr/boot.rs).
 * References: hand-assembled words and the manual's cycle counts (LDI 1, LPM 3, RJMP 2), one per erased word.
 * Classic keeps a zero-filled flash, so it is no reference here.
 */
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import "../setup/register-mcu-modules.js";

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

/**
 * 0: ldi r30,0x00; ldi r31,0x10 (Z = byte 0x1000, past the sketch); lpm r17,Z+; lpm r18,Z; rjmp .+95 words (to word
 * 100, past the hex's end: erased to the flash's end, then PC wraps to 0).
 */
const SKETCH = [0xe0e0, 0xe1f0, 0x9115, 0x9124, 0xc05f];
const FLASH_WORDS = 16384;
const LAP = 1 + 1 + 3 + 3 + 2 + (FLASH_WORDS - 100);

beforeAll(async () => {
  await initCore();
});

describe("erased flash reads 0xFFFF", () => {
  it("LPM of an unprogrammed word gives 0xFF 0xFF, and a jump past the end runs the erased words at one cycle each", () => {
    const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
    const e = new CoreEngine();
    e.load({
      components: [part("gnd", "ground", ["gnd"]), { id: "U1", kind: "arduino_uno", pins, params: { vcc: 5, hex: intelHex(SKETCH), usb_power: 1 } } as Component],
      wires: [w("U1", "gnd", "gnd", "gnd")],
    });
    e.setMcuBreakpoints("U1", [0]);
    e.advance(0.08);
    expect(e.pausedMcus().U1, "paused at word 0").toBe(0);
    const first = e.mcuDebugSnapshot("U1")!.cycles;
    e.resumeMcu("U1");
    e.advance(0.09);
    expect(e.pausedMcus().U1, "back at word 0").toBe(0);
    expect(e.mcuDebugSnapshot("U1")!.cycles - first).toBe(LAP);
    expect([...e.readMcuData("U1", 17, 2)!]).toEqual([0xff, 0xff]);
  });
});
