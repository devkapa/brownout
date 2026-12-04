/**
 * W4-AVR P3 (ruling R172, option iv): an idle Arduino Nano on the SAP-1's bus
 * keeps today's partitioning, so its output-capable pins join the board's
 * stepped supply partition and the bus nets solve there instead of where the
 * SAP-1 alone solves them. The readings are therefore not bit-equal (W4AVR-4
 * measured 1865 of 94592 unequal over 2 s, worst 6.1 nV); this pins that they
 * stay inside W0, and guards what the idle Nano costs per simulated second.
 *
 * The board is the catalog SAP-1, ideal supply, running, program in RAM; the
 * Nano runs the empty sketch (`nano_idle.ino`) with `gnd` on PSU1.neg and
 * d2..d9 on the bus (R12..R19.a), as scripts/perf's probe wired it.
 */
import fs from "node:fs";
import path from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core.js";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";
import { normalizeArduinoNanoPins } from "../../src/circuit/arduino.js";
import { DEFAULT_GENERATOR, defaultBoardsDir, loadSap1, sap1BoardFiles, withProgramInRam, type Sap1Circuit } from "../../scripts/perf/boards.js";

const BOARDS_DIR = process.env.BROWNOUT_SAP1_BOARDS ?? defaultBoardsDir();
const NANO_IDLE_HEX = fs.readFileSync(path.join(__dirname, "../sim/engine/__fixtures__/nano_idle.hex"), "utf8");
const BUS = ["R12", "R13", "R14", "R15", "R16", "R17", "R18", "R19"];

/**
 * The guard on the SAP-1 + idle Nano's cost, ms of wall time per simulated
 * second: the max of 5 reps (best-of-3 each: 112.4 to 113.5) measured on
 * 2026-12-04 at wip/w4avr4 (W4AVR-13, NOTES.md) plus 25 %, rounded: 142. The test takes the best of three runs against it, so
 * one disturbed run does not fail it.
 */
const IDLE_NANO_MS_PER_SIM_S_GUARD = Number(process.env.BROWNOUT_IDLE_NANO_GUARD_MS ?? 142);

function findRunning(): Sap1Circuit | null {
  const file = path.join(BOARDS_DIR, "sap1-max-ideal-running.sim.json");
  if (!fs.existsSync(file) && !fs.existsSync(DEFAULT_GENERATOR)) return null;
  const running = sap1BoardFiles({ boardsDir: BOARDS_DIR, power: "ideal" }).find((b) => b.variant === "running");
  return running ? loadSap1(running.file) : null;
}

const board = findRunning();
if (!board) console.warn(`sap1-idle-nano: SKIPPED. No running SAP-1 board in ${BOARDS_DIR} and no generator at ${DEFAULT_GENERATOR}; set BROWNOUT_SAP1_BOARDS.`);

function circuitOf(nano: boolean): Sap1Circuit {
  const circuit = withProgramInRam(structuredClone(board!));
  if (nano) {
    const pins = normalizeArduinoNanoPins().map((p: { id: string }) => ({ id: p.id }));
    (circuit.components as unknown[]).push({ id: "NANO1", kind: "arduino_nano", label: "NANO1", pins, params: { vcc: 5, hex: NANO_IDLE_HEX, usb_power: 1 } });
    const wires = circuit.wires as unknown[];
    wires.push({ from_component: "NANO1", from_pin: "gnd", to_component: "PSU1", to_pin: "neg" });
    BUS.forEach((r, i) => wires.push({ from_component: "NANO1", from_pin: `d${2 + i}`, to_component: r, to_pin: "a" }));
  }
  return circuit;
}

function runner(nano: boolean): HeadlessRunner {
  const r = new HeadlessRunner({ engine: "core", coreSupportedKinds: CORE_IMPLEMENTED_KINDS });
  r.load(circuitOf(nano) as never);
  if (r.activeEngine !== "core") throw new Error(`core declined: ${JSON.stringify(r.engineFallbackReasons)}`);
  return r;
}

describe.skipIf(!board)("the SAP-1 with an idle Nano on its bus (R172 iv)", () => {
  beforeAll(async () => {
    await initCore();
  });

  it("reads within W0 of the SAP-1 alone over 2 s, every frame", () => {
    const alone = runner(false);
    const withNano = runner(true);
    // Net ids renumber when the Nano's nets join the graph: map each of the
    // SAP-1's nets through a pin on it.
    const netMap = new Map<string, string>([["gnd", "gnd"]]);
    for (const c of circuitOf(false).components) {
      for (const p of c.pins) {
        const a = alone.readout.getNetIdForPin(c.id, p.id);
        const b = withNano.readout.getNetIdForPin(c.id, p.id);
        if (a !== undefined && b !== undefined) netMap.set(a, b);
      }
    }
    let frames = 0;
    let unequal = 0;
    let worstV = 0;
    let worstI = 0;
    const outside: string[] = [];
    for (let k = 1; k <= 120; k++) {
      alone.run({ durationS: 1 / 60 });
      withNano.run({ durationS: 1 / 60 });
      frames++;
      const [ra, rb] = [alone.readout, withNano.readout];
      const va = ra.getNetV();
      const vb = rb.getNetV();
      for (const [id, v] of Object.entries(va)) {
        const w = vb[netMap.get(id)!]!;
        if (Object.is(v, w)) continue;
        unequal++;
        const d = Math.abs(v - w);
        worstV = Math.max(worstV, d);
        if (!(d <= 100e-6 + 1e-3 * Math.abs(v))) outside.push(`netV ${id} frame ${frames}: ${v} vs ${w}`);
      }
      const ia = ra.getElementI();
      const ib = rb.getElementI();
      for (const [id, i] of Object.entries(ia)) {
        const j = ib[id]!;
        if (Object.is(i, j)) continue;
        unequal++;
        const d = Math.abs(i - j);
        worstI = Math.max(worstI, d);
        if (!(d <= 1e-9 + 1e-3 * Math.abs(i))) outside.push(`elementI ${id} frame ${frames}: ${i} vs ${j}`);
      }
      for (const [key, s] of Object.entries(ra.digitalState)) {
        if (rb.digitalState[key] !== s) outside.push(`digital ${key} frame ${frames}: ${s} vs ${rb.digitalState[key]}`);
      }
    }
    console.log(`sap1-idle-nano: ${frames} frames, ${unequal} unequal readings, worst ${worstV} V, ${worstI} A`);
    expect(outside.slice(0, 10)).toEqual([]);
  });

  it.skipIf(!Number.isFinite(IDLE_NANO_MS_PER_SIM_S_GUARD))("costs no more ms per simulated second than the guard", () => {
    const best = Math.min(
      ...[0, 1, 2].map(() => {
        const r = runner(true);
        r.run({ durationS: 0.5 });
        const t0 = performance.now();
        for (let s = 0; s < 2 - 1e-9; s += 0.25) r.run({ durationS: 0.25 });
        return (performance.now() - t0) / 2;
      }),
    );
    console.log(`sap1-idle-nano: best of 3 ${best.toFixed(1)} ms per sim s (guard ${IDLE_NANO_MS_PER_SIM_S_GUARD})`);
    expect(best).toBeLessThanOrEqual(IDLE_NANO_MS_PER_SIM_S_GUARD);
  });
});
