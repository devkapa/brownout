/**
 * PICO2C-F (blocker 74): a Pico watchdog reset restarts the program (PICOWDG's
 * interim `mid-run:pico-watchdog-reset` decline is gone).
 *
 * References: RP2040 datasheet (build of 17 December 2026) 4.7 p.520-524
 * (CTRL.TRIGGER and the counter reaching zero reset what WDSEL selects), 2.13.4
 * p.166 (each PSM block selected and every one after it), 2.14.1 p.169 (a reset
 * RESETS block holds every peripheral, so IO and pads reset and GP25 is let
 * go); MicroPython's `machine.reset` (pico-sdk `watchdog_reboot`, which
 * selects every PSM block but the oscillators) and `machine.WDT(timeout=ms)`
 * (pico-sdk `watchdog_enable`), run on the recorded firmware fixture. WDT's
 * timeout is in milliseconds, so a 500 ms longer one expires 0.5 s later.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { setMcuFirmware } from "../../src/sim/engine/mcu.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Part = SimCircuit["components"][number];
const PINS = ["3v3", "gnd", ...Array.from({ length: 23 }, (_, i) => `gp${i}`), "gp25", "gp26", "gp27", "gp28"];
const LIT = "import time\nfrom machine import Pin, WDT, reset\nPin(25, Pin.OUT).value(1)\n";
/** GP25 driving 1 kOhm to ground through the pin's ~50 Ohm (the PICOWDG fed-watchdog figure). */
const LIT_V = (3.3 * 1000) / 1050;

function board(script: string): SimCircuit {
  return {
    components: [
      { id: "U1", kind: "raspberry_pi_pico", pins: PINS.map((id) => ({ id })), params: { vcc: 3.3, usb_power: 1, script } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      { id: "RL", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } } as Part,
    ],
    wires: [
      { from_component: "U1", from_pin: "gnd", to_component: "G", to_pin: "gnd" },
      { from_component: "U1", from_pin: "gp25", to_component: "RL", to_pin: "a" },
      { from_component: "RL", from_pin: "b", to_component: "G", to_pin: "gnd" },
    ],
  } as SimCircuit;
}

function load(script: string): CoreEngine {
  const core = new CoreEngine();
  core.load(board(script), undefined, { stepS: 1e-4 });
  return core;
}

function led(core: CoreEngine): number {
  return core.getNetV()[core.getNetIdForPin("U1", "gp25")!];
}

/**
 * Advances in 10 ms steps to `until` s, every advance converging; the end of
 * the first step that finds GP25 dark after it was lit (the restart let it go),
 * or null.
 */
function goesDarkAt(core: CoreEngine, until: number): number | null {
  let lit = false;
  for (let k = 1; k * 0.01 <= until; k++) {
    core.advance(k * 0.01);
    expect(core.lastConverged).toBe(true);
    const v = led(core);
    if (v > LIT_V - 0.05) lit = true;
    else if (lit && v < 0.1) return k * 0.01;
  }
  return null;
}

beforeAll(async () => {
  await initCore();
  setMcuFirmware("raspberry_pi_pico", new Uint8Array(readFileSync(join(__dirname, "../fixtures/firmware/pico-micropython.uf2"))));
});

describe("PICO2C-F: a Pico watchdog reset restarts the program", () => {
  it("machine.reset() restarts the chip: GP25 is let go and the run goes on", () => {
    // Lit for 300 ms first, so the 10 ms steps see it lit.
    const core = load(`${LIT}time.sleep_ms(300)\nreset()\n`);
    expect(goesDarkAt(core, 2)).not.toBeNull();
    core.advance(2.5);
    expect(core.lastConverged).toBe(true);
  }, 120_000);

  it("an unfed WDT restarts the chip its timeout after it starts", () => {
    const short = goesDarkAt(load(`${LIT}WDT(timeout=200)\n`), 3);
    const long = goesDarkAt(load(`${LIT}WDT(timeout=700)\n`), 3);
    expect(short).not.toBeNull();
    expect(long).not.toBeNull();
    // The script starts at the same instant in both runs.
    expect(long! - short!).toBeCloseTo(0.5, 2);
  }, 240_000);

  it("runs on, lit, while the program feeds its watchdog", () => {
    const core = load(`${LIT}w = WDT(timeout=200)\nwhile True:\n    w.feed()\n    time.sleep_ms(20)\n`);
    expect(goesDarkAt(core, 1.5)).toBeNull();
    expect(led(core)).toBeCloseTo(LIT_V, 2);
  }, 120_000);

  // PICO2C-G (R-E): the host's reset is a RUN pulse (DS 2.12.5 p.164: the whole chip resets, pins released), its
  // upload the boot ROM's watchdog reboot (pico-bootrom-rp2040 virtual_disk.c safe_reboot). The script was typed into
  // the REPL, so the rebooted firmware does not run it again: GP25 stays dark, as on the chip.
  for (const cause of [undefined, "button", "upload"] as const) {
    it(`resetArduino(${cause ?? "no cause"}) on a Pico restarts it: GP25 let go, no warning, the run goes on`, () => {
      const core = load(LIT);
      let t = 0;
      while (led(core) < LIT_V - 0.05 && t < 2) {
        t = Math.round((t + 0.01) * 100) / 100;
        core.advance(t);
      }
      expect(led(core)).toBeCloseTo(LIT_V, 2);
      core.resetArduino("U1", cause);
      core.advance(t + 0.001);
      expect(led(core)).toBeLessThan(0.1);
      expect(Object.values(core.getWarnings())).toEqual([]);
      core.advance(t + 0.5);
      expect(core.lastConverged).toBe(true);
      expect(led(core)).toBeLessThan(0.1);
    }, 120_000);
  }
});
