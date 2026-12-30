/**
 * W4AVR-26 (W4-AVR P4a): a board's debugging calls on the core vs classic (setMcuBreakpoints, stepMcu, resumeMcu,
 * pausedMcus, mcuDebugSnapshot, readMcuData, resetArduino), and bus event times across a power loss. The core's
 * board runs ahead of the engine; a breakpoint must stop it at classic's PC and cycle, at the engine time that cycle
 * is due, and the time a board stands paused must move only the cycles after it. R176 (EDGEIC6): a power loss holds
 * the board in reset and the power-up resets it, on both engines at the instant the power returns.
 * Fixture: serial_counter (Serial.print at 9600 baud) from test/sim/engine/__fixtures__.
 *
 * AVRCYC3 (ruling 54): "classic" here is avr8js on the manual's cycle counts (avr-manual-time.ts: CBI 2, interrupt
 * entry 4, the SEI/RETI hold), the core's timing; the pauses, steps and reads are held to it exactly.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { setAvr8Module, AVR_START_UP_CYCLES, AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { retimedAvr8 } from "./avr-manual-time.js";

const FIXTURES = join(__dirname, "../sim/engine/__fixtures__");
const HEX = readFileSync(join(FIXTURES, "serial_counter.hex"), "utf8");
const H = 1e-4;

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];
type Engine = SimEngine | CoreEngine;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}
const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

/**
 * The board, and an RC (V1 5 V through 100 k into 1 uF) the circuit keeps simulating while the board is paused. EDGEIC5:
 * tau 100 ms (was 10 ms), so C1 is still charging after the 66 ms start-up lead: 0.42 V over the 20 ms pause.
 */
function circuit(kind: Board): SimCircuit {
  return {
    components: [
      { id: "U1", kind, pins: boardPins(kind).map((id) => ({ id })), params: { vcc: 5, hex: HEX, usb_power: 1 } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      { id: "V1", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } } as Part,
      { id: "R1", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 100000 } } as Part,
      { id: "C1", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 1e-6 } } as Part,
    ],
    wires: [wire("U1", "gnd", "G", "gnd"), wire("V1", "neg", "G", "gnd"), wire("V1", "pos", "R1", "a"), wire("R1", "b", "C1", "a"), wire("C1", "b", "G", "gnd")],
  } as SimCircuit;
}

/** The board powered only from V1 on its 5v pin (USB off), so V1 at 0 V is a power loss. */
function supplied(kind: Board, volts: number, hex = HEX): SimCircuit {
  return {
    components: [
      { id: "U1", kind, pins: boardPins(kind).map((id) => ({ id })), params: { vcc: 5, hex, usb_power: 0 } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      { id: "V1", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: volts } } as Part,
    ],
    wires: [wire("U1", "gnd", "G", "gnd"), wire("V1", "neg", "G", "gnd"), wire("V1", "pos", "U1", "5v")],
  } as SimCircuit;
}

let k = 0;
// EDGEIC5: both engines run a board's first cycle AVR_START_UP_S after the load. Step numbers are the sketch's own,
// after an unrecorded lead of whole steps that covers the start-up (taken in pair()).
const LEAD = Math.ceil(AVR_START_UP_S / H);

/**
 * EDGEIC5e (R172 lag, classic's overrun): a classic board that pauses part-way through a step books the rest of the
 * step as lost time from the cycle it stood at when the step began (sim-engine.ts _advanceMcusAfterAcceptedSolve),
 * but that cycle ran -_cyclesOwed cycles after the step's start: the last instruction of the step before ended past
 * its boundary. Its bus events after the pause are placed that many cycles late; the core resumes the paused cycle
 * at the resume time exactly. EDGEIC5's start-up leaves the boards 1202 cycles on from the step grid, which puts such
 * an overrun at the start of the steps these tests pause in (at 4adb121 those began on the boundary cycle). Each
 * entry: the cycle the board paused at and the cycles classic placed its later events late by.
 */
type ClassicBoard = { cpu: { cycles: number }; _cyclesOwed: number; pausedAt(): number | null };
const CLOCK_HZ = 16e6;
let classicLag: { after: number; cycles: number }[] = [];
const classicBoard = (e: SimEngine): ClassicBoard | undefined => (e as unknown as { state: { arduinos: Map<string, ClassicBoard> } }).state.arduinos.get("U1");
function step(e: Engine): void {
  if (!(e instanceof SimEngine)) return void e.advance((LEAD + k) * H);
  const b = classicBoard(e);
  const owed = b?._cyclesOwed ?? 0;
  const running = b?.pausedAt() === null;
  e.step(H);
  if (b && running && b.pausedAt() !== null && owed !== 0) classicLag.push({ after: b.cpu.cycles, cycles: -owed });
}
function runTo(engines: Engine[], to: number): void {
  while (k < to) {
    k++;
    for (const e of engines) step(e);
  }
}

function pair(c: SimCircuit): [SimEngine, CoreEngine] {
  k = 0;
  classicLag = [];
  const classic = new SimEngine();
  classic.load(c);
  const core = new CoreEngine();
  core.load(c);
  for (let i = 1; i <= LEAD; i++) {
    classic.step(H);
    core.advance(i * H);
  }
  return [classic, core];
}

type Uart = { cycle: number; t: number; value: number };
const uart = (e: Engine): Uart[] => (e.drainMcuBusEvents()["U1"] ?? []).filter((x) => x.bus === "uart").map((x) => ({ cycle: x.cycle, t: x.t, value: (x as { value: number }).value }));

function expectSameUart(classic: Uart[], core: Uart[], min: number): void {
  const m = Math.min(classic.length, core.length);
  expect(m).toBeGreaterThanOrEqual(min);
  // Classic's one-step MCU lag: at most the byte of the last step is in one list only.
  expect(Math.abs(classic.length - core.length), JSON.stringify([classic.length, core.length, classic.slice(0, 2), core.slice(0, 2), classic.at(-1), core.at(-1)])).toBeLessThanOrEqual(1);
  for (let i = 0; i < m; i++) {
    expect(core[i]!.value).toBe(classic[i]!.value);
    expect(core[i]!.cycle).toBe(classic[i]!.cycle);
    const lag = classicLag.filter((l) => core[i]!.cycle > l.after).reduce((sum, l) => sum + l.cycles, 0);
    expect(Math.abs(core[i]!.t - (classic[i]!.t - lag / CLOCK_HZ)), `event ${i}, classic's overrun lag ${lag} cycles`).toBeLessThan(1e-12);
  }
}

function expectSameCpu(classic: SimEngine, core: CoreEngine): void {
  const a = classic.mcuDebugSnapshot("U1")!;
  const b = core.mcuDebugSnapshot("U1")!;
  expect({ ...b, registers: Array.from(b.registers) }).toEqual({ ...a, registers: Array.from(a.registers) });
  expect(Array.from(core.readMcuData("U1", 0, 0x1000)!)).toEqual(Array.from(classic.readMcuData("U1", 0, 0x1000)!));
  expect(Array.from(core.readMcuData("U1", 0x100, 16)!)).toEqual(Array.from(classic.readMcuData("U1", 0x100, 16)!));
}

/**
 * After a reset with no cause the core keeps SRAM (SRAMKEEP; ATmega328P datasheet 15.1 p.72: a reset sets the I/O
 * registers and names no other memory), where classic zero-fills it. The CPU and the register file and I/O space
 * (below 0x100) still match classic's exactly; an SRAM byte may differ only where classic holds 0 and the core holds
 * the byte it had before the reset (`before`): what the C start-up and the sketch wrote since is the same on both.
 */
function expectSameCpuAfterReset(classic: SimEngine, core: CoreEngine, before: number[]): void {
  const a = classic.mcuDebugSnapshot("U1")!;
  const b = core.mcuDebugSnapshot("U1")!;
  expect({ ...b, registers: Array.from(b.registers) }).toEqual({ ...a, registers: Array.from(a.registers) });
  const got = Array.from(core.readMcuData("U1", 0, 0x1000)!);
  const ref = Array.from(classic.readMcuData("U1", 0, 0x1000)!);
  expect(got.length).toBe(ref.length);
  expect(got.slice(0, 0x100)).toEqual(ref.slice(0, 0x100));
  const kept: number[] = [];
  for (let i = 0x100; i < got.length; i++) {
    if (got[i] === ref[i]) continue;
    expect([i, ref[i], got[i]], "differs from classic only by a byte kept through the reset").toEqual([i, 0, before[i]]);
    kept.push(i);
  }
  expect(kept.length, "the sketch left bytes above its stack that the reset kept").toBeGreaterThan(0);
}

beforeAll(async () => {
  await initCore();
  setAvr8Module(retimedAvr8);
});

const BOARDS: Board[] = ["arduino_uno", "arduino_nano"];

describe("AVR start-up from reset on the core vs classic (EDGEIC5c)", () => {
  for (const kind of BOARDS) {
    it(`${kind}: a start-up that ends mid-step (h = 1e-4, 660.25 steps) puts both boards' first instruction at the same cycle`, () => {
      // 1,056,398 whole cycles on both engines: no floating-point noise in the seconds moves either one a cycle.
      const c = circuit(kind);
      const classic = new SimEngine();
      classic.load(c);
      const core = new CoreEngine();
      core.load(c);
      for (let i = 1; i <= 700; i++) {
        classic.step(H);
        core.advance(i * H);
        if (i >= 655) expect(core.mcuDebugSnapshot("U1")!.cycles, `step ${i}`).toBe(classic.mcuDebugSnapshot("U1")!.cycles);
      }
      expect(classic.mcuDebugSnapshot("U1")!.cycles).toBeGreaterThanOrEqual(700 * 1600 - AVR_START_UP_CYCLES);
    });
  }
});

describe("MCU board debugging on the core vs classic (W4AVR-26)", () => {
  for (const kind of BOARDS) {
    it(`${kind}: breakpoint, pause, step, resume and reset as classic's`, () => {
      // Landmarks: where a free-running classic board stands at 8 ms and from 23 ms (inside its print loop). B is the
      // step's target from A, so it is taken at A's stack or above (the step's floor): EDGEIC5's start-up leaves the
      // board 1202 cycles on at each step, and at 23 ms itself it stands inside a deeper call (SP 2246 < 2279), a PC a
      // step with that floor never pauses at, on either engine.
      const [probe] = pair(circuit(kind));
      runTo([probe], 80);
      const A = probe.mcuDebugSnapshot("U1")!.pc;
      const spA = probe.mcuDebugSnapshot("U1")!.sp;
      runTo([probe], 230);
      while (probe.mcuDebugSnapshot("U1")!.sp < spA) runTo([probe], k + 1);
      const B = probe.mcuDebugSnapshot("U1")!.pc;

      const [classic, core] = pair(circuit(kind));
      const both = [classic, core];
      for (const e of both) e.setMcuBreakpoints("U1", [A]);
      runTo(both, 100);
      expect(classic.pausedMcus()).toEqual({ U1: A });
      expect(core.pausedMcus()).toEqual({ U1: A });
      expectSameCpu(classic, core);
      const pausedAt = core.mcuDebugSnapshot("U1")!.cycles;

      // Paused: the board runs nothing, the circuit carries on (C1 charges), no serial comes out.
      for (const e of both) e.drainSerialOutput();
      const vBefore = core.getNetV()[core.getNetIdForPin("C1", "a")!]!;
      runTo(both, 300);
      expect(core.mcuDebugSnapshot("U1")!.cycles).toBe(pausedAt);
      expect(core.pausedMcus()).toEqual({ U1: A });
      const vAfter = core.getNetV()[core.getNetIdForPin("C1", "a")!]!;
      expect(vAfter).toBeGreaterThan(vBefore + 0.3);
      expect(classic.getNetV()[classic.getNetIdForPin("C1", "a")!]!).toBeGreaterThan(vBefore + 0.3);
      expect(core.drainSerialOutput()["U1"] ?? "").toBe(classic.drainSerialOutput()["U1"] ?? "");
      expectSameCpu(classic, core);

      // Resume: past the breakpoint, and paused there next time round, at classic's cycle.
      for (const e of both) e.resumeMcu("U1");
      expect(core.pausedMcus()).toEqual({});
      runTo(both, 600);
      expect(core.pausedMcus()).toEqual(classic.pausedMcus());
      expect(core.pausedMcus()).toEqual({ U1: A });
      expect(core.mcuDebugSnapshot("U1")!.cycles).toBeGreaterThan(pausedAt);
      expectSameCpu(classic, core);

      // Step (breakpoints cleared): to B, at or above the current stack.
      const sp = classic.mcuDebugSnapshot("U1")!.sp;
      for (const e of both) {
        e.setMcuBreakpoints("U1", []);
        e.stepMcu("U1", [B], sp);
      }
      runTo(both, 900);
      expect(core.pausedMcus()).toEqual({ U1: B });
      expect(classic.pausedMcus()).toEqual({ U1: B });
      expectSameCpu(classic, core);

      // Resume with none set: the board runs on; its later bytes are placed after the time it lost paused.
      for (const e of both) {
        e.drainMcuBusEvents();
        e.resumeMcu("U1");
      }
      runTo(both, 2000);
      expect(core.pausedMcus()).toEqual({});
      expectSameUart(uart(classic), uart(core), 30);

      // A breakpoint set while the board runs (it has run ahead of the engine) applies from the engine's time.
      for (const e of both) e.setMcuBreakpoints("U1", [A]);
      runTo(both, 2100);
      expect(core.pausedMcus()).toEqual({ U1: A });
      expectSameCpu(classic, core);

      // Reset: the pause ends, the breakpoint stays (paused again at the first A after boot), and the clock reboots now,
      // its first cycle AVR_START_UP_S on (EDGEIC5: a reset starts the start-up again, so both runs below take LEAD more).
      const before = Array.from(core.readMcuData("U1", 0, 0x1000)!);
      for (const e of both) e.resetArduino("U1");
      classicLag = []; // the reset rebuilds classic's clock from the boot time
      expect(core.pausedMcus()).toEqual({});
      runTo(both, 2300 + LEAD);
      expect(core.pausedMcus()).toEqual({ U1: A });
      expectSameCpuAfterReset(classic, core, before);
      for (const e of both) {
        e.setMcuBreakpoints("U1", []);
        e.resumeMcu("U1");
        e.drainSerialOutput();
        e.drainMcuBusEvents();
      }
      runTo(both, 3500 + LEAD);
      expectSameUart(uart(classic), uart(core), 30);
    });
  }

  it("a component that is not a board has no debugging", () => {
    const [, core] = pair(circuit("arduino_uno"));
    expect(core.mcuDebugSnapshot("R1")).toBeNull();
    expect(core.readMcuData("R1", 0, 4)).toBeNull();
    core.setMcuBreakpoints("R1", [0]);
    expect(core.pausedMcus()).toEqual({});
  });
});

describe("MCU board bus event times across a power loss (W4AVR-26, R176)", () => {
  // R176 (EDGEIC6) replaced freeze-and-resume: at or below VBOT the board is held in reset, and when the power
  // returns it resets (resetArduino) and runs the sketch from address 0 after the start-up. What the old machine
  // made and nobody drained by then goes with it, as on a user reset; a pause does not survive the reset either.
  for (const kind of BOARDS) {
    it(`${kind}: an event made before the outage and drained during it keeps its time, as classic's; after the power-up only the new run's events are left`, () => {
      const [classic, core] = pair(supplied(kind, 5));
      const both = [classic, core];
      runTo(both, 1500);
      const off = (LEAD + k) * H;
      for (const e of both) e.load(supplied(kind, 0));
      runTo(both, 1600);
      // Drained while the board is held in reset: the bytes made before the outage, at their times.
      const a = uart(classic);
      const b = uart(core);
      expect(b.length).toBeGreaterThan(5);
      for (const x of b) expect(x.t).toBeLessThanOrEqual(off + H);
      expectSameUart(a, b, 20);
      runTo(both, 1800);
      const on = (LEAD + k) * H;
      for (const e of both) e.load(supplied(kind, 5));
      runTo(both, 3000);
      const a2 = uart(classic);
      const b2 = uart(core);
      // Every event left is the new run's, made after the start-up from the power-up reset.
      expect(b2.length).toBeGreaterThan(5);
      for (const x of [...a2, ...b2]) expect(x.t).toBeGreaterThan(on + AVR_START_UP_S);
      expectSameUart(a2, b2, 5);
    });

    it(`${kind}: a board paused across a power loss: the power-up reset clears the pause and the sketch runs again (W4AVR-28, R176)`, () => {
      const [probe] = pair(supplied(kind, 5));
      runTo([probe], 80);
      const A = probe.mcuDebugSnapshot("U1")!.pc;
      const [classic, core] = pair(supplied(kind, 5));
      const both = [classic, core];
      for (const e of both) e.setMcuBreakpoints("U1", [A]);
      runTo(both, 100);
      for (const e of both) expect(e.pausedMcus()).toEqual({ U1: A });
      for (const e of both) e.setMcuBreakpoints("U1", []);
      runTo(both, 150);
      for (const e of both) e.load(supplied(kind, 0));
      runTo(both, 180);
      // Still paused while held in reset (nobody resumed it). The bytes made before the pause, drained now:
      // the power loss cuts a frame the paused chip had not finished (the hold tri-states TxD, datasheet 15.1
      // p.72 and 24.7 p.231), so core drains only the frames that ended by the pause. Classic keeps its
      // start-time rule and also delivers the cut one. Here the sketch's byte at cycle 2446 is 190 cycles into
      // its 16,640-cycle frame (UBRR0 207, U2X0) when the breakpoint pauses the chip at cycle 2636.
      for (const e of both) expect(e.pausedMcus()).toEqual({ U1: A });
      {
        const paused = core.mcuDebugSnapshot("U1")!.cycles;
        const io = core.readMcuData("U1", 0xc0, 6)!;
        const frame = ((io[4]! | (io[5]! << 8)) + 1) * (io[0]! & 2 ? 8 : 16) * 10;
        const ca = uart(classic);
        const cb = uart(core);
        const ended = ca.filter((x) => x.cycle + frame <= paused);
        expect(ca.length - ended.length, "exactly one frame cut by the power loss").toBe(1);
        expect(cb.length).toBe(ended.length);
        expectSameUart(ended, cb, 0);
      }
      // Classic's overrun lag (classicLag) belongs to the old machine's cycles; the reset starts a new count.
      classicLag = [];
      const on = (LEAD + k) * H;
      for (const e of both) e.load(supplied(kind, 5));
      runTo(both, 181);
      for (const e of both) expect(e.pausedMcus(), "the reset cleared the pause").toEqual({});
      runTo(both, 180 + LEAD + 400);
      expectSameCpu(classic, core);
      const a = uart(classic);
      const b = uart(core);
      expect(b.filter((e) => e.t > on + AVR_START_UP_S).length).toBeGreaterThan(5);
      expectSameUart(a, b, 10);
    });

    it(`${kind}: serial typed while unpowered is lost with the old machine at the power-up reset; typed after the start-up it is echoed (W4AVR-31, R176)`, () => {
      const echo = readFileSync(join(FIXTURES, "serial_echo.hex"), "utf8");
      const [classic, core] = pair(supplied(kind, 5, echo));
      const both = [classic, core];
      runTo(both, 203);
      for (const e of both) e.load(supplied(kind, 0, echo));
      runTo(both, 210);
      for (const e of both) e.writeSerialInput("U1", "q");
      runTo(both, 230);
      for (const e of both) e.load(supplied(kind, 5, echo));
      runTo(both, 231);
      // A breakpoint set (none) rewinds a board that ran ahead to the engine's time.
      for (const e of both) e.setMcuBreakpoints("U1", []);
      runTo(both, 230 + LEAD + 200);
      for (const e of both) expect(e.drainSerialOutput()["U1"] ?? "", "the byte typed while unpowered is lost").toBe("");
      for (const e of both) e.writeSerialInput("U1", "r");
      runTo(both, 230 + LEAD + 400);
      expect(core.drainSerialOutput()["U1"]).toBe("R");
      expect(classic.drainSerialOutput()["U1"]).toBe("R");
      expectSameUart(uart(classic), uart(core), 1);
      expectSameCpu(classic, core);
    });
  }
});

describe("R176 (EDGEIC6): an AVR board resets at or below VBOT and starts its sketch over when the power returns", () => {
  // boot_count counts its boots in EEPROM byte 0 and prints "boot n" (9600 baud). Uno/Nano extended fuse 0xFD:
  // BOD at VBOT 2.7 V typical (ATmega328/P 42735B Table 32-8); VPOT 1.5 V typical rising (Table 32-7).
  const BOOT = readFileSync(join(FIXTURES, "boot_count.hex"), "utf8");
  const said = (e: Engine): string => e.drainSerialOutput()["U1"] ?? "";
  for (const kind of BOARDS) {
    for (const [what, low] of [["the battery pulled and restored", 0], ["a dip to 2.0 V, below VBOT and above VPOT", 2.0]] as const) {
      it(`${kind}: ${what}: the sketch boots again after the start-up from reset, its EEPROM kept, on both engines`, () => {
        const [classic, core] = pair(supplied(kind, 5, BOOT));
        const both = [classic, core];
        runTo(both, 1000);
        for (const e of both) {
          expect(said(e)).toBe("boot 1\r\n");
          expect(e.readMcuEeprom("U1")![0]).toBe(1);
        }
        for (const e of both) e.load(supplied(kind, low, BOOT));
        runTo(both, 1500);
        for (const e of both) e.load(supplied(kind, 5, BOOT));
        const back = k;
        // Inside the start-up from reset the board runs nothing.
        runTo(both, back + LEAD - 20);
        for (const e of both) expect(said(e), "nothing inside the start-up").toBe("");
        runTo(both, back + LEAD + 1000);
        for (const e of both) {
          expect(said(e), "the sketch ran again from address 0").toBe("boot 2\r\n");
          expect(e.readMcuEeprom("U1")![0], "the EEPROM kept boot 1").toBe(2);
        }
      });
    }

    it(`${kind}: the BOD's hysteresis: a slow sag to 2.69 V runs on; held by an outage, a slow recovery to 2.71 V stays held; above VBOT+ it boots, on both engines`, () => {
      // EDGEIC6b: ATmega328/P 42735B Table 32-7 p.370 (VHYST 50 mV), section 15.5 p.74 (VBOT- = VBOT - VHYST/2,
      // 2.675 V; VBOT+ = VBOT + VHYST/2, 2.725 V). V1 behind 10 ohm into 1 mF (tau under 10 ms): every change is a
      // slow sag or recovery. The board's idle load (5 V / 45 mA on the Uno, 20 mA on the Nano, classic's
      // MCU_BOARD_IDLE_CURRENT_A) divides V1, so V1 is set for the board's supply `volts`. One threshold at 2.7 V
      // reset the board at 2.69 V and released it at 2.71 V.
      const rIdle = 5 / (kind === "arduino_uno" ? 0.045 : 0.02);
      const rc = (volts: number): SimCircuit => {
        const c = supplied(kind, (volts * (rIdle + 10)) / rIdle, BOOT);
        c.components.push({ id: "R1", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 10 } } as Part, { id: "C1", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 1e-3 } } as Part);
        c.wires = [wire("U1", "gnd", "G", "gnd"), wire("V1", "neg", "G", "gnd"), wire("V1", "pos", "R1", "a"), wire("R1", "b", "U1", "5v"), wire("C1", "a", "U1", "5v"), wire("C1", "b", "G", "gnd")];
        return c;
      };
      const [classic, core] = pair(rc(5));
      const both = [classic, core];
      runTo(both, 1000);
      for (const e of both) expect(said(e)).toBe("boot 1\r\n");
      for (const e of both) e.load(rc(2.69));
      runTo(both, 2000);
      for (const e of both) e.load(rc(5));
      runTo(both, 2000 + LEAD + 1000);
      for (const e of both) {
        expect(said(e), "a sag above VBOT- does not reset the board").toBe("");
        expect(e.readMcuEeprom("U1")![0]).toBe(1);
      }
      const at = k;
      for (const e of both) e.load(rc(0));
      runTo(both, at + 1000);
      for (const e of both) e.load(rc(2.71));
      runTo(both, at + 1000 + LEAD + 2000);
      for (const e of both) {
        expect(said(e), "below VBOT+ the BOD still holds the reset").toBe("");
        expect(e.readMcuEeprom("U1")![0]).toBe(1);
      }
      for (const e of both) e.load(rc(5));
      runTo(both, at + 3000 + 2 * LEAD + 1000);
      for (const e of both) {
        expect(said(e), "released above VBOT+, the sketch boots again").toBe("boot 2\r\n");
        expect(e.readMcuEeprom("U1")![0]).toBe(2);
      }
    });

    it(`${kind}: a sag to 2.8 V, above VBOT, leaves the board running on both engines`, () => {
      const [classic, core] = pair(supplied(kind, 5));
      const both = [classic, core];
      runTo(both, 500);
      for (const e of both) uart(e);
      for (const e of both) e.load(supplied(kind, 2.8));
      runTo(both, 1500);
      const during = both.map((e) => uart(e));
      for (const u of during) expect(u.length, "bytes printed during the sag").toBeGreaterThan(5);
      expectSameUart(during[0]!, during[1]!, 5);
    });
  }
});
