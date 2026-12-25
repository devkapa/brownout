/**
 * AVRCYC4 item 2 (blocker 54, ruling 45): pulseIn with timer 0's overflow interrupt left on, on pulses whose phase
 * against timer 0 is fixed, each reading derived exactly from the manual's cycle counts. Not classic.
 *
 * Fixture: test/sim/engine/__fixtures__/pulse_isr.ino (its header has the construction), built with arduino-cli 1.4.1
 * and arduino:avr 1.8.7 (avr-gcc 7.3.0-atmel3.6.1-arduino7) for arduino:avr:uno; disassembly in devolt
 * ship-logs/avrcyc4/pulse_isr/pulse_isr.dis. D9 (OC1A) toggles every 45056 cycles, at 1.625 + 2.75 i of timer 0's
 * overflows (16384 cycles each) after both timers start; D9 is wired to D8, which pulseIn times.
 *
 * Cycle counts, AVR Instruction Set Manual DS40002198A, AVRe column (LD 2, CPSE 1 or 2 skipping one word, RJMP 2,
 * BRxx 1 or 2, PUSH/POP/LDS/STS 2, ADIW 2, RETI 4), on countPulseASM (arduino:avr 1.8.7 wiring_pulse.S):
 * - loop 2 (wait for the pulse to start), LD AND CPSE RJMP SUBI SBC SBC SBC BREQ: 11 cycles a read;
 * - from the read that sees the pulse to loop 3's first read, LD AND CPSE(skip) MOV x4 RJMP: 11 cycles;
 * - loop 3 (count while in the pulse), LD AND CP BREQ LDI SUB SBC x3 CP CPC x3 BREQ: 16 cycles a read.
 * TIMER0_OVF (the Arduino core's millis tick, __vector_16 in the disassembly): response 4 (7810D 6.7.1 p.15), JMP 3,
 * then 87 on the path with timer0_fract + 3 < 125 (BRCC not taken), RETI 4: 98 cycles; the fract path (BRCC taken 2,
 * LDI ADD ADIW ADC ADC RJMP 8, in place of BRCC 1 ADIW ADC ADC 4) takes 5 more: 103.
 *
 * A pulse of W cycles holding n overflows, k of them on the fract path (every one at least 2048 cycles from both
 * edges, so all n land inside loop 3 and none in loop 2's last read or loop 3's last): loop 2's read that sees it is
 * u cycles after its edge, u in [0, 11] (11 a read exactly at the edge that still takes the old level), and loop 3's
 * reads are at edge + u + 11 + 16 j, delayed by n x 98 + 5 k once the ISRs have run. pulseIn's width is how many of
 * them come before the far edge: ceil((W - 11 - 98 n - 5 k - u) / 16). The fixture's halves make that one integer for
 * every u (asserted below), so the reading does not depend on where loop 2 stood; the reading is
 * clockCyclesToMicroseconds(width * 16 + 16) = width + 1 us (wiring_pulse.c, integer arithmetic: ruling 45).
 */
import { beforeAll, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

const HEX = readFileSync(new URL("../sim/engine/__fixtures__/pulse_isr.hex", import.meta.url), "utf-8");
const OVERFLOW = 16384;
const HALF = 45056;
const FIRST_EDGE = 1.625; // overflows after the timers start
const LOOP2 = 11;
const TO_LOOP3 = 11;
const LOOP3 = 16;
const ISR = 98;
const FRACT_EXTRA = 5;
/** The halves pulseIn times, in order: LOW 1, 3, 5, 7, 9, 11, then HIGH 14. */
const HALVES = [1, 3, 5, 7, 9, 11, 14];

/** timer0_fract from 0, +3 an overflow: overflow m takes the fract path when it carries past 125. */
const fractPath = (m: number) => Math.floor((3 * m) / 125) > Math.floor((3 * (m - 1)) / 125);

function expected(half: number): { n: number; k: number; reading: number } {
  const from = FIRST_EDGE + (2.75 * half);
  const to = from + 2.75;
  const inside: number[] = [];
  for (let m = Math.ceil(from); m < to; m++) inside.push(m);
  for (const m of inside) expect(Math.min(m - from, to - m) * OVERFLOW, `half ${half} overflow ${m}`).toBeGreaterThanOrEqual(2048);
  const n = inside.length;
  const k = inside.filter(fractPath).length;
  const room = HALF - TO_LOOP3 - n * ISR - k * FRACT_EXTRA;
  const widths = new Set(Array.from({ length: LOOP2 + 1 }, (_, u) => Math.ceil((room - u) / LOOP3)));
  expect([...widths], `half ${half}: one width for every loop-2 phase`).toHaveLength(1);
  return { n, k, reading: [...widths][0]! + 1 };
}

function circuit(): SimCircuit {
  const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}) => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
  const w = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
  return {
    components: [
      part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
      { id: "U1", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((p) => ({ id: p.id })), params: { vcc: 5, hex: HEX, usb_power: 1 } },
      part("r", "resistor", ["a", "b"], { resistance: 1000 }),
    ],
    wires: [w("U1", "gnd", "vcc", "neg"), w("r", "a", "U1", "d9"), w("r", "b", "U1", "d8")],
  } as SimCircuit;
}

beforeAll(async () => {
  await initCore();
});

describe("pulseIn with timer 0's interrupt on, against the manual's cycle counts (AVRCYC4)", () => {
  it("the derivation: three overflows a LOW half, two in half 14, the second (overflow 42) on the fract path", () => {
    expect(HALVES.map((h) => [expected(h).n, expected(h).k])).toEqual([[3, 0], [3, 0], [3, 0], [3, 0], [3, 0], [3, 0], [2, 1]]);
    expect(Array.from({ length: 84 }, (_, i) => i + 1).filter(fractPath)).toEqual([42, 84]);
    // 45056 - 11 - 294 = 44751 = 16 x 2796 + 15: width 2797; 45056 - 11 - 196 - 5 = 44844 = 16 x 2802 + 12: 2803.
    expect(HALVES.map((h) => expected(h).reading)).toEqual([2798, 2798, 2798, 2798, 2798, 2798, 2804]);
  });

  for (const [name, frame] of [["1 ms", 1e-3], ["whole run", 0.14]] as const) {
    it(`the core reads each half exactly, ${name} frames`, () => {
      const e = new CoreEngine();
      e.load(circuit());
      let serial = "";
      for (let t = 0; t < 0.14 - 1e-12; ) {
        e.advance((t = Math.min(0.14, t + frame)));
        serial += e.drainSerialOutput().U1 ?? "";
      }
      const m = /W((?: \d+){7})/.exec(serial);
      expect(m, serial).not.toBeNull();
      expect(m![1].trim().split(" ").map(Number)).toEqual(HALVES.map((h) => expected(h).reading));
    });
  }
});
