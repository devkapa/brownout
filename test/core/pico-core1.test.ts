/**
 * PICO2C (blocker 69, ruling 61): a Pico program that starts core 1 runs on
 * both cores. CORE1R reported it unsupported (`mid-run:pico-core1-launch`);
 * that report is gone.
 *
 * References (classic has no core 1): RP2040 Datasheet 2.8.2 p.132-133
 * (core 1 started through the FIFO launch sequence); MicroPython's `_thread`
 * runs the new thread on core 1 (ports/rp2 `mpthreadport.c`,
 * `multicore_launch_core1`). The thread drives GP25 high through 1 kOhm
 * plus the pin's ~50 Ohm, the value pico-watchdog.test.ts reads.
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
// The thread (core 1) lights GP25; the main thread only sleeps.
const SCRIPT = "import _thread, time\nfrom machine import Pin\ndef f():\n    Pin(25, Pin.OUT).value(1)\n_thread.start_new_thread(f, ())\nwhile True:\n    time.sleep_ms(10)\n";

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

beforeAll(async () => {
  await initCore();
  setMcuFirmware("raspberry_pi_pico", new Uint8Array(readFileSync(join(__dirname, "../fixtures/firmware/pico-micropython.uf2"))));
});

describe("PICO2C: a Pico program using core 1 runs", () => {
  it("MicroPython's _thread lights GP25 from core 1 and the run goes on", () => {
    const core = new CoreEngine();
    core.load(board(SCRIPT), undefined, { stepS: 1e-4 });
    for (let k = 1; k * 0.01 <= 1.5; k++) {
      core.advance(k * 0.01);
      expect(core.lastConverged).toBe(true);
    }
    expect(core.getNetV()[core.getNetIdForPin("U1", "gp25")!]).toBeCloseTo((3.3 * 1000) / 1050, 2);
  });
});
