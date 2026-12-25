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
 * - analogRead (wiring_analog.c) starts a conversion with ADSC; the input is sampled 1.5 ADC clocks (12 us at the
 *   Arduino's /128 prescaler) after the start (7810D section 24.4, Table 24-1, p.208), and the result is
 *   floor(1024 V / AVCC) (24.7, p.211). The sketch stamps each read with micros() since D12 rose (4 us steps); the
 *   sample is taken 2-18 us after its stamp (the call's lead-in, the stamp's 4 us and the 12 us), so the reading must
 *   lie in the closed form's range over that window, within ADC_TOL.
 * Each case runs at three frame sizes (1 ms, 1/60 s, the whole run in one advance).
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { FRAMES, pollCircuit, runPoll } from "./poll-read-circuit.js";
import "../setup/register-mcu-modules.js";

const SINE_HIGH_US = (0.5 - Math.asin(0.2) / Math.PI) * 1000;
const PULSE_TOL = 3;
const ADC_TOL = 2;
const adcAt = (t: number) => Math.min(1023, Math.floor((1024 * (2.5 + 2.5 * Math.sin(2 * Math.PI * 50 * t))) / 5));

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
    // NOT FIXED (POLL1, cap): the board takes A0's volts at its AdcStart stop from the partition's last commit
    // (a staircase 300-700 us stale here, devolt ship-logs/poll/NOTES.md); it needs a re-solve at the conversion's
    // instant. it.fails until then: drop `.fails` with that fix.
    it.fails(`analogRead samples a 50 Hz sine at its conversion's instant, ${frameName} frames`, () => {
      const { serial, marker } = runPoll(pollCircuit(4, "slow sine"), frame);
      const reads = [...serial.matchAll(/A (\d+) (\d+)/g)].map((m) => ({ t: Number(m[1]) * 1e-6, v: Number(m[2]) }));
      expect(reads.length, serial).toBe(32);
      expect(marker).toBeGreaterThan(AVR_START_UP_S);
      for (const { t, v } of reads) {
        const at = [2, 6, 10, 14, 18].map((us) => adcAt(marker + t + us * 1e-6));
        expect(v, `read at ${t * 1e6} us: ${v} vs ${at.join(",")}`).toBeGreaterThanOrEqual(Math.min(...at) - ADC_TOL);
        expect(v, `read at ${t * 1e6} us: ${v} vs ${at.join(",")}`).toBeLessThanOrEqual(Math.max(...at) + ADC_TOL);
      }
    });
  }
});
