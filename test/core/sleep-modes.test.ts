/**
 * SLEEP1 (release blocker 56): avr/sleep.h and the watchdog on an Uno, on the core, held to the ATmega328P datasheet
 * (Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016; Microchip DS40002061B carries the same sections). The sketch
 * is test/sim/engine/__fixtures__/sleep_wdt.ino (arduino-cli 1.4.1, arduino:avr 1.8.7; disassembly in devolt
 * ship-logs/sleep1/build/out/sleep_wdt.dis).
 * - Power-down, INT0 armed LOW (D4 open): 14.6 p.64 stops every generated clock, so Timer0 and millis() stand still
 *   while asleep ("dm=0": millis() across the sleep). The wake (14.2 p.62): the start-up time, 16K CK on the Uno's low
 *   fuse 0xFF (Table 13-4 p.52, CKSEL0 = 1, SUT = 11), four cycles of halt, the interrupt's four-cycle entry (6.7.1
 *   p.15), the vector's JMP (3) and the naked routine's first instruction, `sbi PORTB,5`: D13 rises 16384 + 4 + 4 + 3
 *   cycles after D2 falls (the 5 Hz square's edge at 100 ms, 3.0 V being the board's read level). D13 is seen through
 *   a 74HC04, as attach-interrupt.test.ts sees it, whose RESPONSE (6 us, measured there with this gate) bounds what
 *   the gate and the recorder add.
 * - The watchdog (D4 grounded): Interrupt mode at WDP 0 wakes power-down every 2K cycles of its 128 kHz oscillator
 *   (Table 15-2 p.81, 13.7 p.55: 16 ms), each wake toggling D13 in WDT_vect, so like edges (two apart, one gate
 *   direction) are 32 ms apart to the cycle. Then System Reset mode: the next timeout resets the board, which boots
 *   again (13.2.2 p.50: time-out and start-up). The chip sets WDRF (bit 3, 15.9.1 p.79), but the Uno's reset runs
 *   its bootloader first, the image registered here (RESETAREF2: arduino:avr 1.8.7's optiboot, read at test time by
 *   test/setup/avr-bootloader-image.ts, run from flash by core/src/mcu/avr/boot.rs; it clears MCUSR and switches the
 *   watchdog off), so the sketch reads "mcusr=0" (SLEEP1 expected the bare chip's "mcusr=8"),
 *   and, D4 still grounded, starts the watchdog run again; its next reset falls after the run's end.
 * Classic (avr8js) has neither sleep nor a watchdog, so it is no reference here.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import "../setup/register-mcu-modules.js";
import { setMcuBootloader } from "../../src/sim/engine/mcu.js";
import { AVR_BOOTLOADER_IMAGE, needsImage } from "../setup/avr-bootloader-image.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/sleep_wdt.hex"), "utf-8");
const CLOCK_HZ = 16e6;
/** Table 13-4: 16K CK from Power-down; 14.2: 4; 6.7.1: 4; the vector's JMP: 3. */
const WAKE_TO_SBI = (16384 + 4 + 4 + 3) / CLOCK_HZ;
/** attach-interrupt.test.ts RESPONSE: what the 74HC04 and the recorder add to a board pin's edge (measured there). */
const RESPONSE = 6e-6;
/** Table 15-2, WDP 0: 2048 cycles of the 128 kHz watchdog oscillator. */
const WDT_PERIOD = 2048 / 128e3;

function circuit(watchdog: boolean): SimCircuit {
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    { id: "U1", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((p) => ({ id: p.id })), params: { vcc: 5, hex: HEX, usb_power: 1 } } as Component,
    part("g", "74hc04", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]),
    part("rg", "resistor", ["a", "b"], { resistance: 1000 }),
    // 5 Hz, 0-5 V: high for the first 100 ms, low from 100 ms.
    part("gen", "signal_gen", ["pos", "neg"], { waveform: "square", frequency: 5, amplitude: 2.5, offset: 2.5, rSource: 0 }),
  ];
  const wires = [w("U1", "gnd", "vcc", "neg"), w("g", "vcc", "vcc", "pos"), w("g", "gnd", "vcc", "neg"), w("g", "1a", "U1", "d13"), w("gen", "neg", "vcc", "neg"), w("gen", "pos", "rg", "a"), w("rg", "b", "U1", "d2")];
  if (watchdog) wires.push(w("U1", "d4", "vcc", "neg"));
  return { components: comps, wires };
}

function run(c: SimCircuit, T: number, frame: number): { d13: number[]; serial: string } {
  const e = new CoreEngine();
  e.load(c);
  e.enableTrace(true);
  e.clearTrace();
  let serial = "";
  for (let t = 0; t < T - 1e-12; ) {
    e.advance((t = Math.min(T, t + frame)));
    serial += e.drainSerialOutput().U1 ?? "";
  }
  return { d13: e.readTrace().filter((x) => x.key === "g/1y").map((x) => x.t), serial };
}

describe("SLEEP1: AVR sleep modes and the watchdog (Atmel-42735B sections 14, 15.8)", () => {
  beforeAll(async () => {
    setMcuBootloader("arduino_uno", AVR_BOOTLOADER_IMAGE);
    await initCore();
  });

  for (const frame of [0.12, 1 / 60, 1e-3]) {
    it(`power-down: millis() stands still and INT0's low level wakes after the start-up (frame ${frame})`, () => {
      const { d13, serial } = run(circuit(false), 0.12, frame);
      // dm=0 with the wake at 100 ms: the sketch slept from about 77 ms (after its delay(10)), so Timer0 stood still
      // for those 23 ms (a SLEEP that did not stop the core also prints dm=0, but rises D13 at once).
      expect(serial).toBe("mcusr=0\r\ndm=0\r\n");
      // The first g/1y entry is D13 driven low by DDRB (1y high); the wake's rise is the next.
      const rise = d13.filter((t) => t > 0.1);
      expect(rise.length, `D13 edges ${d13}`).toBe(1);
      expect(rise[0] - 0.1).toBeGreaterThanOrEqual(WAKE_TO_SBI);
      expect(rise[0] - 0.1).toBeLessThanOrEqual(WAKE_TO_SBI + RESPONSE);
    });

    it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`watchdog: interrupt mode wakes power-down every 16 ms, then system reset mode resets through the registered bootloader (frame ${frame})`), () => {
      const { d13, serial } = run(circuit(true), 0.32, frame);
      expect(serial).toBe("mcusr=0\r\nmcusr=0\r\n");
      // The gate's output moves first at the first toggle (D13 floating, then DDRB's low, read alike); the six
      // toggles are the first six entries.
      const toggles = d13.slice(0, 6);
      expect(toggles.length, `D13 edges ${d13}`).toBe(6);
      for (let i = 2; i < toggles.length; i++) expect(Math.abs(toggles[i] - toggles[i - 2] - 2 * WDT_PERIOD), `toggles ${toggles}`).toBeLessThan(0.5 / CLOCK_HZ);
    });
  }
});
