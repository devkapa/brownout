/**
 * W7-R7d (P6): classic's Pico from a normal board document (`raspberry_pi_pico` with `params.script`, the
 * MicroPython UF2 registered for the kind as the app's worker registers it) compiles to the kind-102 record and runs
 * on the core: the script reaches the REPL at classic's step cadence and lights GP25. scripts/perf/pico-corpus.ts is
 * the full judge against classic.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { compileCircuit } from "../../src/core/compile/index.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CORE_KIND_CODES } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { setMcuFirmware } from "../../src/sim/engine/mcu.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Part = SimCircuit["components"][number];
const PINS = ["3v3", "gnd", ...Array.from({ length: 23 }, (_, i) => `gp${i}`), "gp25", "gp26", "gp27", "gp28"];
const SCRIPT = "from machine import Pin\nPin(25, Pin.OUT).value(1)\n";

function board(script: string, usb = 1): SimCircuit {
  return {
    components: [
      { id: "U1", kind: "raspberry_pi_pico", pins: PINS.map((id) => ({ id })), params: { vcc: 3.3, usb_power: usb, script } } as Part,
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

describe("the Pico from a board document (W7-R7d)", () => {
  it("compiles to the kind-102 record, its regulator and its idle load", () => {
    const r = compileCircuit(board(SCRIPT), undefined, { stepS: 1e-4 });
    expect(r.ok ? [] : r.reasons).toEqual([]);
    if (!r.ok) return;
    const kinds = r.compiled.devices.filter((d) => d.componentId === "U1").map((d) => d.kind);
    expect(kinds).toEqual(["raspberry_pi_pico", "raspberry_pi_pico", "raspberry_pi_pico", "raspberry_pi_pico"]);
    expect(CORE_KIND_CODES.raspberry_pi_pico).toBe(102);
  });

  it("runs the script on the core and lights GP25", () => {
    const core = new CoreEngine();
    core.load(board(SCRIPT), undefined, { stepS: 1e-4 });
    const led = core.getNetIdForPin("U1", "gp25")!;
    core.advance(0.005);
    expect(core.getNetV()[led]).toBeLessThan(1e-6);
    core.advance(1.0);
    expect(core.getNetV()[led]).toBeCloseTo((3.3 * 1000) / 1050, 2);
    core.dispose();
  }, 120_000);

  it("drains the board's USB CDC text through drainSerialOutput, each byte once (W7-R7e)", () => {
    const core = new CoreEngine();
    core.load(board("print('h' + 'i')\n"), undefined, { stepS: 1e-4 });
    core.advance(1.0);
    const text = core.drainSerialOutput()["U1"] ?? "";
    expect(text).toContain("MicroPython");
    expect(text).toContain("raw REPL");
    expect(text).toContain("OKhi\r\n");
    expect(core.drainSerialOutput()).toEqual({});
    core.advance(1.2);
    expect(core.drainSerialOutput()["U1"] ?? "").not.toContain("hi");
    core.dispose();
  }, 120_000);

  it("reads the pads the circuit sees, in classic's drive-state names (W7-R7f, test-only)", () => {
    const core = new CoreEngine();
    core.load(board("from machine import Pin\nPin(14, Pin.IN, Pin.PULL_UP)\nPin(25, Pin.OUT).value(1)\n"), undefined, { stepS: 1e-4 });
    core.advance(0.002);
    expect(core.picoPadStates()["U1"]!["gp14"]).toBe("input-pulldown");
    core.advance(1.0);
    const pads = core.picoPadStates()["U1"]!;
    expect(Object.keys(pads)).toHaveLength(27);
    expect([pads["gp14"], pads["gp25"], pads["gp13"]]).toEqual(["input-pullup", "out-high", "input-pulldown"]);
    core.dispose();
  }, 120_000);
});
