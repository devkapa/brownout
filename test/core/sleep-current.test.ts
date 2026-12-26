/**
 * SLEEP3 (release blocker 56, SLEEP2 item 2): a sleeping Uno's supply current, held to the ATmega328P datasheet's
 * typical characteristics (Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016, section 34.1, 5.0 V, 25 C; the
 * read-off is in devolt ship-logs/sleep3/NOTES.md): the chip draws 9.67 mA awake at 16 MHz (Figure 34-2) and 0.136 uA
 * in power-down with the watchdog off (Figure 34-11). The board's other 35.33 mA (regulator, USB chip, power LED: the
 * rest of classic's 45 mA idle current) stays on, so the board's 5 V current drops by the chip's difference and no
 * more. A program whose flash holds no SLEEP keeps classic's one 45 mA resistor.
 * The program (hand-assembled, the bytes below): r19:r18 counted down from 0 (65,536 x 4 cycles, 16.4 ms), then
 * SMCR = SM power-down | SE, SLEEP, RJMP . (no interrupt enabled: it sleeps on). The board's start-up from power-on
 * is 66.024875 ms (Table 13-4, low fuse 0xFF), so it runs awake from 66 ms to 82.4 ms and sleeps after.
 */
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import "../setup/register-mcu-modules.js";

type Component = SimCircuit["components"][number];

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

const DELAY = [0xe020, 0xe030, 0x5021, 0x4030, 0xf7e9];
const POWER_DOWN = [...DELAY, 0xe005, 0xbf03, 0x9588, 0xcfff];
const NO_SLEEP = [...DELAY, 0xcfff];
/** Figure 34-2 (active, 16 MHz, 5.0 V) and Figure 34-11 (power-down, WDT off, 25 C, 5.0 V). */
const ICC_ACTIVE_A = 9.67e-3;
const ICC_POWER_DOWN_A = 0.136e-6;
/** Classic MCU_BOARD_IDLE_CURRENT_A for the Uno. */
const UNO_IDLE_A = 0.045;
const START_UP_S = 66.024875e-3;

/** The 5 V source's current into an Uno running `words` (USB off), awake (4 ms after the start-up) and asleep (30 ms). */
function supply(words: number[]): [number, number] {
  const c: SimCircuit = {
    components: [
      { id: "vcc", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } },
      { id: "U1", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((p) => ({ id: p.id })), params: { vcc: 5, hex: intelHex(words), usb_power: 0 } } as Component,
    ],
    wires: [
      { from_component: "U1", from_pin: "5v", to_component: "vcc", to_pin: "pos" },
      { from_component: "U1", from_pin: "gnd", to_component: "vcc", to_pin: "neg" },
    ],
  };
  const e = new CoreEngine();
  e.load(c);
  const at = (t: number): number => {
    e.advance(t);
    return Math.abs(e.getElementI()["vcc"]!);
  };
  return [at(START_UP_S + 4e-3), at(START_UP_S + 30e-3)];
}

describe("SLEEP3: a sleeping Uno draws the chip's datasheet current in place of its awake share", () => {
  beforeAll(async () => {
    await initCore();
  });

  it("power-down: the board's 5 V current drops by Figure 34-2 less Figure 34-11; the rest of the board stays", () => {
    const [awake, asleep] = supply(POWER_DOWN);
    // 0.1 nA: the solver's 1e-12 S gmin on the 5 V node carries 5 pA.
    expect(Math.abs(awake - UNO_IDLE_A)).toBeLessThan(1e-10);
    expect(Math.abs(asleep - (UNO_IDLE_A - ICC_ACTIVE_A + ICC_POWER_DOWN_A))).toBeLessThan(1e-10);
    expect(Math.abs(awake - asleep - (ICC_ACTIVE_A - ICC_POWER_DOWN_A))).toBeLessThan(1e-10);
  });

  it("a program with no SLEEP in flash keeps classic's 45 mA, awake throughout", () => {
    const [awake, later] = supply(NO_SLEEP);
    expect(Math.abs(awake - UNO_IDLE_A)).toBeLessThan(1e-10);
    expect(Math.abs(later - UNO_IDLE_A)).toBeLessThan(1e-10);
  });
});
