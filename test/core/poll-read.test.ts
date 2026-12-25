/**
 * POLL1 (release blocker 39): a polled read sees the solved voltage at the instant of the read. An Uno runs
 * poll_reads.ino (test/sim/engine/__fixtures__, arduino-cli 1.4.1, arduino:avr 1.8.7), which polls D8 or samples A0
 * while it drives nothing, so no event of the circuit falls inside the measurement: the input moves only with the
 * signal generator. References are closed forms, not classic:
 * - The board reads HIGH at 0.6 Vcc (3.0 V, the ATmega328P's VIH minimum, Atmel 7810D-AVR-01/15 Table 28-1), and D8
 *   draws nothing (pull-up off), so a 1 kHz 2.5 +- 2.5 V sine is HIGH from asin(0.2) to pi - asin(0.2) of each
 *   period: two level changes a period (40 in 20 ms, one either way for the window's phase), HIGH for 435.9 us and
 *   LOW for 564.1 us. A 1 kHz 0-5 V square is HIGH and LOW for 500 us each.
 * - pulseIn (arduino:avr 1.8.7 wiring_pulse.c, countPulseASM) counts 16-cycle loops (7810D section 31 cycle counts,
 *   disassembly devolt ship-logs/poll/poll_reads.dis, countPulseASM+0x42 to +0x5c) and converts with clockCyclesToMicroseconds(width *
 *   16 + 16): within PULSE_TOL of the width. The sketch turns interrupts off around it (timer 0's overflow vector
 *   would stop the count for its length when it lands inside a pulse).
 * - analogRead (wiring_analog.c) starts a conversion with ADSC. The conversion starts at the ADC clock's next rising
 *   edge (the /128 prescaler, 8 us, counts from ADEN's set in init()) and the input is sampled 1.5 ADC clocks (12 us)
 *   after that start, 13.5 (108 us) for the first conversion after ADEN (ATmega328P 7810D-AVR-01/15 section 23.4,
 *   p.209; Table 23-1, p.210); the result is floor(1024 V / AVCC) (23.7, p.215), AVCC the board's own 5 V above its
 *   GND (AVCC1, release blocker 61: the USB Uno's rail sits near 4.98 V under its idle draw and moves by under 0.1 mV
 *   with its pins, so the closed form is taken at the lowest and the highest AVCC any frame showed, the instant's
 *   lying between). The sketch stamps each read with
 *   micros() since D12 rose (4 us steps), so a normal read's sample lies 12-28 us after its stamp (the stamp's 4 us,
 *   the call's lead-in up to 4 us, the prescaler phase up to 8 us, then 12 us) and the first read's 108-124 us after:
 *   the reading must lie within ADC_TOL of the closed form's range over that window.
 * Each case runs at three frame sizes (1 ms, 1/60 s, the whole run in one advance).
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { FRAMES, pollCircuit, runPoll } from "./poll-read-circuit.js";
import "../setup/register-mcu-modules.js";
import { readFileSync } from "node:fs";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { avrRunningEngine } from "./suites/avr-running-engine.js";

const SINE_HIGH_US = (0.5 - Math.asin(0.2) / Math.PI) * 1000;
const PULSE_TOL = 3;
const ADC_TOL = 1;
const adcAt = (t: number, avcc: number) => Math.min(1023, Math.floor((1024 * (2.5 + 2.5 * Math.sin(2 * Math.PI * 50 * t))) / avcc));

beforeAll(async () => {
  await initCore();
});

describe("a polled read sees the solved voltage at the instant of the read (POLL1)", () => {
  for (const [frameName, frame] of FRAMES) {
    for (const mode of [0, 1] as const) {
      for (const d2Tie of [false, true]) {
        // With D2 tied, D8 is 100/101 of the sine: it crosses 3.0 V at asin(0.212), still twice a period.
        it(`${mode ? "PINB tight loop" : "digitalRead loop"} counts a 1 kHz sine's 40 changes in 20 ms${d2Tie ? ", D2 low through 100k" : ""}, ${frameName} frames`, () => {
          const { serial } = runPoll(pollCircuit(mode, "sine", d2Tie), frame);
          const n = Number(/E (\d+)/.exec(serial)?.[1]);
          expect(n, serial).toBeGreaterThanOrEqual(39);
          expect(n, serial).toBeLessThanOrEqual(41);
        });
      }
    }
    for (const mode of [2, 3] as const) {
      for (const input of ["sine", "square"] as const) {
        const want = input === "square" ? 500 : mode === 2 ? SINE_HIGH_US : 1000 - SINE_HIGH_US;
        it(`pulseIn(${mode === 2 ? "HIGH" : "LOW"}) times a 1 kHz ${input} at ${want.toFixed(1)} us, ${frameName} frames`, () => {
          const { serial } = runPoll(pollCircuit(mode, input), frame);
          const m = new RegExp(`${mode === 2 ? "H" : "L"}((?: \\d+){6})`).exec(serial);
          expect(m, serial).not.toBeNull();
          for (const v of m![1].trim().split(" ").map(Number)) expect(Math.abs(v - want), serial).toBeLessThanOrEqual(PULSE_TOL);
        });
      }
    }
    // POLL4: fixed. Before, the board took A0's volts at the ADSC store from the partition's last commit (a
    // staircase 300-700 us stale, devolt ship-logs/poll/NOTES.md); the sample is now taken at its sample-and-hold
    // instant, with the partition re-solved there.
    it(`analogRead samples a 50 Hz sine at its conversion's sample-and-hold instant, ${frameName} frames`, () => {
      const { serial, marker, avcc: [lo, hi] } = runPoll(pollCircuit(4, "slow sine"), frame);
      expect(hi, "the USB rail sits below 5 V").toBeLessThan(5);
      const reads = [...serial.matchAll(/A (\d+) (\d+)/g)].map((m) => ({ t: Number(m[1]) * 1e-6, v: Number(m[2]) }));
      expect(reads.length, serial).toBe(32);
      expect(marker).toBeGreaterThan(AVR_START_UP_S);
      reads.forEach(({ t, v }, i) => {
        const from = i === 0 ? 108 : 12;
        const at = [lo, hi].flatMap((avcc) => Array.from({ length: 33 }, (_, k) => adcAt(marker + t + (from + k * 0.5) * 1e-6, avcc)));
        const msg = `read ${i} at ${Math.round(t * 1e6)} us: ${v} vs ${Math.min(...at)}..${Math.max(...at)}`;
        expect(v, msg).toBeGreaterThanOrEqual(Math.min(...at) - ADC_TOL);
        expect(v, msg).toBeLessThanOrEqual(Math.max(...at) + ADC_TOL);
      });
    });
  }
});

// POLL2 step 0: the release-blocker finding's own circuit, sketch and engine path (UNJUDGED2, devolt ship-logs/unjudged2
// probe-poll-core.log): mcu-pin-sync's "a waveform on wiring the program drives" with sine_edges_poll.ino, an Uno past
// its start-up (the core-suites stand-in, avrRunning), no 5 V source and no 74HC04, stepped by engine.step. D8 is
// 100/101 of a 1 kHz 2.5 +- 2.5 V sine (D2 low through 100k, the sine through 1k), so the closed form is POLL1's: two
// crossings of VIH a period, 40 in 20 ms (one either way for the window's phase). At fec2b81d the core read 0 (1 ms
// frames) and 3 (1/60 s, whole run): reads took the level of the partition's last commit, 300-700 us apart.
// POLL1's own count cases passed at fec2b81d only because of their 74HC04 (the D12 marker): with it the sine's
// partition took twice the steps (464 vs 232 stepped steps over the run, devolt ship-logs/poll2/step0-variants.log), so
// a read stale by up to one step still caught every crossing (E 39); without it the same circuit read E 11.
describe("the finding's circuit: a tight PINB loop on a sine the board does not drive (POLL2)", () => {
  const hex = readFileSync(new URL("../sim/engine/__fixtures__/sine_edges_poll.hex", import.meta.url), "utf-8");
  const part = (id: string, kind: string, pins: string[], params: Record<string, number> = {}) => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
  const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
  for (const [frameName, frame] of [["1 ms", 1e-3], ["1/60 s", 1 / 60], ["40 ms", 0.04]] as const) {
    it(`counts 40 level changes in 20 ms, ${frameName} frames`, () => {
      const engine = avrRunningEngine();
      engine.load({
        components: [
          { id: "uno", kind: "arduino_uno", pins: cloneArduinoUnoPins().map((p) => ({ id: p.id })), params: { vcc: 5, hex, usb_power: 1 } },
          part("r", "resistor", ["a", "b"], { resistance: 100_000 }), part("rg", "resistor", ["a", "b"], { resistance: 1000 }),
          part("gen", "signal_gen", ["pos", "neg"], { frequency: 1000, amplitude: 2.5, offset: 2.5 }),
        ],
        wires: [wire("uno", "d2", "r", "a"), wire("r", "b", "uno", "d8"), wire("gen", "pos", "rg", "a"), wire("rg", "b", "uno", "d8"), wire("gen", "neg", "uno", "gnd")],
      } as SimCircuit);
      let serial = "";
      for (let i = 0; i < Math.ceil(0.04 / frame) && !/E \d+\r?\n/.test(serial); i++) {
        engine.step(frame);
        serial += engine.drainSerialOutput().uno ?? "";
      }
      const n = Number(/E (\d+)/.exec(serial)?.[1]);
      expect(n, serial).toBeGreaterThanOrEqual(39);
      expect(n, serial).toBeLessThanOrEqual(41);
    });
  }
});
