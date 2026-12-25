/**
 * POLL4 (release blocker 39): shiftIn from a part the board clocks, whose inputs move on their own. An Uno runs
 * shiftin_ext.ino (test/sim/engine/__fixtures__, arduino-cli 1.4.1, arduino:avr 1.8.7): each frame pulses a 74HC165's
 * /PL low (D8) and shifts Q7 (D10) in with shiftIn on CP (D9), 24 frames about 270 us apart. D6, D5 and DS come from
 * signal generator squares (500 Hz, 1300 Hz, 700 Hz, 0-5 V; a square rises at n P, falls at n P + P / 2), the other
 * parallel inputs are tied (D7 1, D4 1, D3 0, D2 1, D1 0, D0 1). References are closed forms, not classic:
 * - 74HC165 (TI SN74HC165, SCLS116H, revised December 2015: description p.1, Table 1 "Function Table" in 8.4,
 *   p.13): while /PL (SH/LD) is low the parallel inputs are loaded independently of CP, so the register holds them at
 *   /PL's rise; each low-to-high CP with /PL high and CP_INH low shifts Q0 <- DS, Qn <- Qn-1; Q7 is the last stage.
 * - shiftIn (wiring_shift.c) raises CP before each digitalRead, MSB first: read i (i = 0..6) sees D(6 - i) as loaded,
 *   read 7 sees DS as sampled at the first CP rise. The byte is D6 D5 D4 D3 D2 D1 D0 DS.
 * - The sketch stamps each frame with micros() since D12 rose (4 us steps; the 74HC04 on D12 marks that instant), so
 *   /PL rises 0-16 us after the stamp and the first CP rise 0-24 us after it (the stamp's 4 us, then the
 *   digitalWrite calls). A square bit whose edge falls inside its window may read either level; every other bit must
 *   match exactly.
 * Each case runs at three frame sizes (1 ms, 1/60 s, the whole run in one advance).
 */
import { readFileSync } from "node:fs";
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { FRAMES, runPoll } from "./poll-read-circuit.js";
import "../setup/register-mcu-modules.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const HEX = readFileSync(new URL("../sim/engine/__fixtures__/shiftin_ext.hex", import.meta.url), "utf-8");
const HC165 = ["/pl", "cp", "d4", "d5", "d6", "d7", "/q7", "gnd", "ds", "d0", "d1", "d2", "d3", "q7", "cp_inh", "vcc"];
const GENS: [string, string, number][] = [["ga", "d6", 500], ["gb", "d5", 1300], ["gc", "ds", 700]];

function circuit(): SimCircuit {
  const comps: Component[] = [
    part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    { id: "U1", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((p) => ({ id: p.id })), params: { vcc: 5, hex: HEX, usb_power: 1 } } as Component,
    part("g", "74hc04", ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"]),
    part("u165", "74hc165", HC165),
  ];
  const wires = [
    w("U1", "gnd", "vcc", "neg"), w("g", "vcc", "vcc", "pos"), w("g", "gnd", "vcc", "neg"), w("g", "1a", "U1", "d12"),
    w("u165", "vcc", "vcc", "pos"), w("u165", "gnd", "vcc", "neg"), w("u165", "cp_inh", "vcc", "neg"),
    w("u165", "/pl", "U1", "d8"), w("u165", "cp", "U1", "d9"), w("u165", "q7", "U1", "d10"),
    ...["d7", "d4", "d2", "d0"].map((p) => w("u165", p, "vcc", "pos")), ...["d3", "d1"].map((p) => w("u165", p, "vcc", "neg")),
  ];
  for (const [id, pin, frequency] of GENS) {
    comps.push(part(id, "signal_gen", ["pos", "neg"], { waveform: "square", frequency, amplitude: 2.5, offset: 2.5, rSource: 0 }));
    wires.push(w(id, "neg", "vcc", "neg"), w(id, "pos", "u165", pin));
  }
  return { components: comps, wires };
}

/** The square's level over [a, b]: 1 or 0, or null when it has an edge inside. */
function squareOver(f: number, a: number, b: number): 0 | 1 | null {
  const high = (t: number) => ((f * t) % 1 + 1) % 1 < 0.5;
  const n = Math.ceil((b - a) * f * 4) + 2;
  const lv = high(a);
  for (let k = 1; k <= n; k++) if (high(a + ((b - a) * k) / n) !== lv) return null;
  return lv ? 1 : 0;
}

beforeAll(async () => {
  await initCore();
});

describe("shiftIn from a 74HC165 whose inputs move with signal generators (POLL4)", () => {
  for (const [frameName, frame] of FRAMES) {
    it(`reads D6..D0 as loaded at /PL's rise and DS at the first CP rise, ${frameName} frames`, () => {
      const { serial, marker } = runPoll(circuit(), frame);
      const reads = [...serial.matchAll(/S (\d+) (\d+)/g)].map((m) => ({ t: Number(m[1]) * 1e-6, v: Number(m[2]) }));
      expect(reads.length, serial).toBe(24);
      expect(Number.isFinite(marker)).toBe(true);
      const seen = new Set<number>();
      for (const [i, { t, v }] of reads.entries()) {
        const pl = [marker + t, marker + t + 16e-6] as const;
        const cp = [marker + t, marker + t + 24e-6] as const;
        // bit 7..0 = D6 D5 D4 D3 D2 D1 D0 DS
        const want: (0 | 1 | null)[] = [squareOver(500, ...pl), squareOver(1300, ...pl), 1, 0, 1, 0, 1, squareOver(700, ...cp)];
        want.forEach((b, k) => {
          if (b !== null) expect((v >> (7 - k)) & 1, `frame ${i} at ${Math.round(t * 1e6)} us: ${v.toString(2).padStart(8, "0")}, bit ${7 - k}`).toBe(b);
        });
        seen.add(v);
      }
      // The inputs move between frames: the bytes are not all one value.
      expect(seen.size).toBeGreaterThan(3);
    });
  }
});
