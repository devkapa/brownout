/**
 * PICOWDG (release blocker 74, interim): the core has no RP2040 reset, so a
 * watchdog reset is reported through the mid-run decline path, never run past.
 *
 * References: RP2040 datasheet (build of 17 December 2026) 4.7 p.520-524 (CTRL.TRIGGER and the
 * counter reaching zero reset what WDSEL selects); MicroPython's `machine.reset`
 * (pico-sdk `watchdog_reboot`) and `machine.WDT(timeout=ms)` (pico-sdk
 * `watchdog_enable`), run on the recorded firmware fixture. WDT's timeout is in
 * milliseconds, so a 500 ms one that is not fed expires 0.5 s after it starts.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { coreAdvanceFailureReason, CoreUnsupportedError } from "../../src/core.js";
import { coreFailureReasons } from "../../src/core/select.js";
import { initCore } from "../../src/core/wasm.js";
import { setMcuFirmware } from "../../src/sim/engine/mcu.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Part = SimCircuit["components"][number];
const PINS = ["3v3", "gnd", ...Array.from({ length: 23 }, (_, i) => `gp${i}`), "gp25", "gp26", "gp27", "gp28"];
const LIT = "import time\nfrom machine import Pin, WDT, reset\nPin(25, Pin.OUT).value(1)\n";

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

const REASON = "mid-run:pico-watchdog-reset";

/** Advances in 10 ms steps to `until` s; the step's end and the reason at the first failed advance. */
function failsAt(core: CoreEngine, until: number): { t: number; reason: string } | null {
  for (let k = 1; k * 0.01 <= until; k++) {
    core.advance(k * 0.01);
    if (!core.lastConverged) return { t: k * 0.01, reason: coreAdvanceFailureReason(core.lastAdvanceFailure) };
  }
  return null;
}

beforeAll(async () => {
  await initCore();
  setMcuFirmware("raspberry_pi_pico", new Uint8Array(readFileSync(join(__dirname, "../fixtures/firmware/pico-micropython.uf2"))));
});

describe("PICOWDG: a Pico watchdog reset is reported unsupported", () => {
  it("fails the advance on machine.reset()", () => {
    const failed = failsAt(load(`${LIT}reset()\n`), 2);
    expect(failed?.reason).toBe(REASON);
  }, 120_000);

  it("fails the advance when an unfed WDT expires, its timeout after it starts", () => {
    const short = failsAt(load(`${LIT}WDT(timeout=200)\n`), 3);
    const long = failsAt(load(`${LIT}WDT(timeout=700)\n`), 3);
    expect(short).not.toBeNull();
    expect(long).not.toBeNull();
    // The script starts at the same instant in both runs.
    expect(long!.t - short!.t).toBeCloseTo(0.5, 2);
    expect([short!.reason, long!.reason]).toEqual([REASON, REASON]);
  }, 240_000);

  it("runs on while the program feeds its watchdog", () => {
    const core = load(`${LIT}w = WDT(timeout=200)\nwhile True:\n    w.feed()\n    time.sleep_ms(20)\n`);
    expect(failsAt(core, 1.5)).toBeNull();
    expect(core.lastConverged).toBe(true);
    expect(core.getNetV()[core.getNetIdForPin("U1", "gp25")!]).toBeCloseTo((3.3 * 1000) / 1050, 2);
  }, 120_000);

  it("a failed advance reads mid-run:pico-watchdog-reset, whole", () => {
    const message = "pico-watchdog-reset: the Pico's watchdog reset it at 0.5 s";
    expect(coreAdvanceFailureReason({ code: -4, message })).toBe(REASON);
    expect(coreFailureReasons(new CoreUnsupportedError(["pico-watchdog-reset"]))).toEqual(["pico-watchdog-reset"]);
  });

  it("resetArduino on a Pico latches pico_reset_unsupported once and keeps running", () => {
    const core = load(LIT);
    core.advance(0.01);
    expect(() => core.resetArduino("U1")).not.toThrow();
    expect(() => core.resetArduino("U1")).not.toThrow();
    const warned = Object.values(core.getWarnings()).filter((w) => w.code === "pico_reset_unsupported");
    expect(warned.map((w) => [w.componentId, w.since])).toEqual([["U1", 0.01]]);
    core.advance(0.02);
    expect(core.lastConverged).toBe(true);
  }, 120_000);
});
