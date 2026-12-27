/**
 * SLEEP2 (release blocker 56): the reset path of the Uno and the Nano runs their bootloader, as arduino:avr 1.8.7
 * ships it (bootloaders/optiboot/optiboot_atmega328.hex, https://github.com/arduino/ArduinoCore-avr/tree/1.8.7/bootloaders/optiboot, the image both boards' records name: boards.txt
 * uno.bootloader.file and nano.menu.cpu.atmega328.bootloader.file). The sketch is
 * test/sim/engine/__fixtures__/wdt_swreset.ino (arduino-cli 1.4.1, arduino:avr 1.8.7, built for the Uno; the same
 * image runs on both boards).
 * - Optiboot reads and clears MCUSR and, unless the reset was external, switches the watchdog off and jumps to
 *   address 0. So after a watchdog reset the sketch reads
 *   MCUSR 0 and runs with the watchdog stopped: the `wdt_enable(WDTO_15MS); for (;;);` software reset restarts once
 *   and the sketch runs on ("boot n=0 mcusr=0", then "run" and D13 toggling to the end). A bare ATmega328P keeps
 *   WDRF, whose WDE stays forced on at 16 ms (Atmel-42735B 15.9.2 p.81): that reset-loops.
 * - The boot reset address (high fuse, BOOTRST programmed): the Uno's 0xDE puts it at word 0x3F00 (BOOTSZ 11,
 *   optiboot's first word); the Nano's 0xDA at word 0x3C00 (BOOTSZ 01, Atmel-42735B Table 30-7 p.343, Table 31-6 p.349), so a Nano runs the 768
 *   erased words below optiboot first, one cycle each, before optiboot's same 26 cycles: after the watchdog reset the
 *   same image's D13 rise comes 768 cycles later on the Nano than on the Uno. (Power-on and brown-out stay on the bare
 *   chip's timeline for now, boot.rs POWER_ON_BOOT: the first boots of both boards are alike to the cycle.)
 * RESETAREF2: the bootloader is the image registered here (`setMcuBootloader`), arduino:avr 1.8.7's optiboot read at
 * test time (test/setup/avr-bootloader-image.ts, never copied into this repository) and run from flash by the core;
 * the cycle counts above are what running it gives. Without the file these tests skip, naming it.
 * Classic (avr8js) runs no bootloader and has no watchdog, so it is no reference here.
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
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/wdt_swreset.hex"), "utf-8");
const CLOCK_HZ = 16e6;
/** Words 0x3C00-0x3EFF: the Nano's boot section below optiboot, erased, one cycle each. */
const NANO_SLIDE = 0x3f00 - 0x3c00;

function circuit(kind: "arduino_uno" | "arduino_nano"): SimCircuit {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  if (kind === "arduino_nano") pins.push({ id: "a6" }, { id: "a7" });
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    { id: "U1", kind, pins, params: { vcc: 5, hex: HEX, usb_power: 1 } } as Component,
    part("g", "74hc04", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]),
    // Holds D13 low while the reset makes it an input.
    part("rd", "resistor", ["a", "b"], { resistance: 10000 }),
  ];
  const wires = [w("U1", "gnd", "vcc", "neg"), w("g", "vcc", "vcc", "pos"), w("g", "gnd", "vcc", "neg"), w("g", "1a", "U1", "d13"), w("rd", "a", "U1", "d13"), w("rd", "b", "vcc", "neg")];
  return { components: comps, wires };
}

function run(c: SimCircuit, T: number, frame: number): { d13: { t: number; v: number }[]; serial: string } {
  const e = new CoreEngine();
  e.load(c);
  e.enableTrace(true);
  e.clearTrace();
  let serial = "";
  for (let t = 0; t < T - 1e-12; ) {
    e.advance((t = Math.min(T, t + frame)));
    serial += e.drainSerialOutput().U1 ?? "";
  }
  return { d13: e.readTrace().filter((x) => x.key === "g/1y").map((x) => ({ t: x.t, v: Number(x.value) })), serial };
}

/** D13's rises: the gate's output (a logic level, 0 or 1) going to 0 (it starts at 1, untraced). */
function rises(d13: { t: number; v: number }[]): number[] {
  return d13.filter((x, k) => x.v < 0.5 && (k === 0 || d13[k - 1].v >= 0.5)).map((x) => x.t);
}

describe("SLEEP2: the board's bootloader on each reset (optiboot, arduino:avr 1.8.7)", () => {
  beforeAll(async () => {
    setMcuBootloader("arduino_uno", AVR_BOOTLOADER_IMAGE);
    setMcuBootloader("arduino_nano", AVR_BOOTLOADER_IMAGE);
    await initCore();
  });

  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    for (const frame of [0.1, 1 / 60]) {
      it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}: wdt_enable(WDTO_15MS) restarts once, the sketch reads MCUSR 0 and runs on (frame ${frame})`), () => {
        const { d13, serial } = run(circuit(kind), 0.4, frame);
        expect(serial).toBe("boot n=255 mcusr=0\r\nboot n=0 mcusr=0\r\nrun\r\n");
        // Runs on: D13 toggles every 10 ms to the end of the run.
        expect(d13.at(-1)!.t, `g/1y ${JSON.stringify(d13.slice(-3))}`).toBeGreaterThan(0.38);
      });
    }
  }

  it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage("after the watchdog reset the Nano's D13 rise comes 768 cycles after the Uno's: its boot reset address is 0x3C00"), () => {
    const uno = rises(run(circuit("arduino_uno"), 0.25, 0.25).d13);
    const nano = rises(run(circuit("arduino_nano"), 0.25, 0.25).d13);
    expect(uno.length, `uno ${uno}`).toBeGreaterThanOrEqual(2);
    expect(nano.length, `nano ${nano}`).toBeGreaterThanOrEqual(2);
    expect(Math.abs(nano[0] - uno[0]), `first boots: uno ${uno[0]} nano ${nano[0]}`).toBeLessThan(0.5 / CLOCK_HZ);
    expect(Math.abs(nano[1] - uno[1] - NANO_SLIDE / CLOCK_HZ), `uno ${uno} nano ${nano}`).toBeLessThan(0.5 / CLOCK_HZ);
  });
});
