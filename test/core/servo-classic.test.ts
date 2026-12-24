/**
 * W4AVR-41 (W4-AVR phase 5b, the servo, part B): a hobby servo whose SIG is a board's pin, core against classic
 * (compile/boards.ts `compileServoKind`, core/src/mcu/avr/servo.rs, ics.rs `update_servos`, CoreEngine
 * `getServoState`). The sketch is classic's own servo_precision fixture (a 24,591-cycle HIGH pulse on D9 every ~12.5
 * ms: 1.5369375 ms, 96.649 degrees), on the Uno and the Nano. Both engines step 100 us; the core's frame `k` is held
 * against classic's `k + 1` (a board edge shows one step late on classic, the ruled MCU lag).
 *
 * What may differ (ship-logs NOTES, W4AVR-40 "Differences part B's judge must allow"): the shaft mid-move by up to
 * maxSpeed * h (the core moves from the fall's instant, classic from the start of the step), the velocity (the core's
 * is +-speed while moving, classic's travel/h of the last step), and the load on the frame either side of a switch
 * (the core switches at the arrival instant, classic on the step after). Those frames are skipped for currents and
 * levels; every other aligned frame is held to W0 (100 uV + 1e-3 |v|, 1 nA + 1e-3 |i|).
 *
 * The steps (`servoEdges`): the pulse ends on D9's (PB1) first fall, sketch cycle ~24,595, and is decoded there; a
 * move then takes (96.64875 - 90) deg at 600 x V / 4.8 deg/s, V the supply volts while it moves, so it arrives that
 * long after the fall. Each falls on `physicalStep` of its cycle (edge-steps.ts) on the core; classic's step for each
 * change is written beside it, its recorded 0.10.0 limit.
 *
 * Fail-first: SERVO_FAILFIRST=1 loads the core with servo out of the implemented kinds; every case then fails.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { expectChanges, physicalStep, traceDrives, type Edge } from "./edge-steps.js";
import { AVR_START_UP_CYCLES, AVR_START_UP_S } from "../../src/sim/engine/arduino.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CoreUnsupportedError } from "../../src/core/errors.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type ServoEngineState, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

const H = 1e-4;
const MAX_SPEED = 600; // deg/s, classic's default (servo-physics.ts)
const KINDS = process.env.SERVO_FAILFIRST ? new Set([...CORE_IMPLEMENTED_KINDS].filter((k) => k !== "servo")) : CORE_IMPLEMENTED_KINDS;
const HEX = readFileSync(join(__dirname, "../sim/engine/__fixtures__/servo_precision.hex"), "utf8");

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}

const board = (id: string, kind: Board): Part => ({ id, kind, pins: boardPins(kind).map((p) => ({ id: p })), params: { vcc: 5, hex: HEX, usb_power: 1 } }) as Part;
const servo = (params: Record<string, unknown> = {}): Part =>
  ({ id: "SV1", kind: "servo", pins: [{ id: "sig" }, { id: "vplus" }, { id: "gnd" }], params: { idleR: 330, minPulseMs: 1, maxPulseMs: 2, minAngle: 0, maxAngle: 180, ...params } }) as Part;

/**
 * servo_precision's circuit (test/fixtures/arduino-corpus/servo_precision.sim.json): SIG on `sig` (D9 unless
 * miswired), VPLUS on the board's 5V or, given `supplyV`, on a bench source of its own; `extra` adds a resistor
 * across 5V (a reload that changes nothing of the servo's).
 */
function servoCircuit(
  kind: Board,
  { sig = "d9" as string | null, supplyV = null as number | null, extra = false, params = {} as Record<string, unknown> } = {},
): SimCircuit {
  const components: Part[] = [board("U1", kind), { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part, servo(params)];
  const wires: Wire[] = [wire("U1", "gnd", "G", "gnd"), wire("U1", "gnd", "SV1", "gnd")];
  if (sig) wires.push(wire("U1", sig, "SV1", "sig"));
  if (supplyV === null) wires.push(wire("U1", "5v", "SV1", "vplus"));
  else {
    components.push({ id: "VS", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: supplyV } } as Part);
    wires.push(wire("VS", "pos", "SV1", "vplus"), wire("VS", "neg", "U1", "gnd"));
  }
  if (extra) {
    components.push({ id: "R1", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } } as Part);
    wires.push(wire("U1", "5v", "R1", "a"), wire("U1", "gnd", "R1", "b"));
  }
  return { components, wires } as SimCircuit;
}

interface Frame {
  netV: Record<string, number>;
  elementI: Record<string, number>;
  servo: ServoEngineState | undefined;
}

interface Run {
  classic: Frame[];
  core: Frame[];
  /** The steps an edit reloaded both engines at. */
  edits: number[];
  /** The step both ran at (classic's `h`, the core's `stepS`). */
  h: number;
}

/**
 * Steps both engines to `seconds` at step `h` (W4AVR-42: the core told the same `h`, `stepS`); `edits` reloads both
 * with a new circuit at a step.
 */
function runBoth(circuit: SimCircuit, seconds: number, edits: { at: number; circuit: SimCircuit }[] = [], h = H): Run {
  const classic = new SimEngine();
  classic.load(circuit);
  const core = new CoreEngine();
  core.load(circuit, KINDS, { stepS: h });
  const out: Run = { classic: [], core: [], edits: edits.map((e) => e.at), h };
  const steps = Math.round(seconds / h);
  // EDGEIC5: both engines run a board's first cycle AVR_START_UP_S after the load. The steps and the edits are the
  // sketch's own time, after an unrecorded lead of whole steps that covers the start-up.
  const lead = Math.ceil(AVR_START_UP_S / h);
  for (let i = 1; i <= lead; i++) {
    classic.step(h);
    core.advance(i * h);
  }
  for (let i = 1; i <= steps; i++) {
    for (const e of edits) {
      if (e.at === i) {
        classic.load(e.circuit);
        core.load(e.circuit, KINDS, { stepS: h });
      }
    }
    classic.step(h);
    core.advance((lead + i) * h);
    const cs = classic.getServoState("SV1");
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() }, servo: cs ? { ...cs } : undefined });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() }, servo: core.getServoState("SV1") });
  }
  core.dispose();
  return out;
}

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

const DRIVES = traceDrives(HEX, 0.004);
/** The fall that ends the first pulse, and the sketch cycles the move from 90 degrees then takes on `volts`. */
const FALL = DRIVES("B1", "fall", 0);
const travel = (volts: number): number => Math.round(((96.64875 - 90) / ((MAX_SPEED * volts) / 4.8)) * 16e6);

/** A servo's record without the shaft and its supply volts: [pulseMs, targetAngle, powered, moving, loadResistance]. */
const record = (f: Frame): string => JSON.stringify(f.servo && [f.servo.pulseMs, f.servo.targetAngle, f.servo.powered, f.servo.moving, f.servo.loadResistance]);
const IDLE = 330;
const rest = (powered: boolean) => [null, 90, powered, false, IDLE];
const decoded = (powered: boolean, moving = false, load = IDLE) => [1.5369375, 96.64875, powered, moving, load];

/** Each engine's changes: the core's on the physical steps, classic's on its recorded ones. */
interface Changes {
  core: Edge[];
  classic: Edge[];
  /** Classic's recorded lag on the move's own start (0 or 1 step): the core's shaft at k is held against classic's at k + lag. */
  lag?: number;
}
const both = (rows: Edge[]): Changes => ({ core: rows, classic: rows });
/** A shaft that never moves: the decode only. */
const held = (powered: boolean): Changes => both([[1, 1, rest(powered)], [physicalStep(FALL), 15, decoded(powered)]]);
const UNDRIVEN: Changes = both([[1, 1, rest(true)]]);
/**
 * MEMLOSS2 14b: a servo whose supply is below its logic level (core LOGIC_OFF_V, 3 V, an estimate) decodes nothing:
 * the core stays at rest. Classic keeps decoding at any supply, its recorded steps (classic is frozen; the level has no
 * datasheet to fix it by).
 */
const LOGIC_OFF: Changes = { core: [[1, 1, rest(false)]], classic: held(false).classic };

/**
 * The first move at step `h`: decode and start on the fall's step, arrival `travel(volts)` cycles after it. Classic
 * shows the move over at `[stopped]` with the moving load still on, and drops the load on the step after (its way);
 * `late` is its decode step, and `loadOn` the step it turns the moving load on where that is after the decode.
 */
function moved(load: number, volts: number, classic: { late: number; stopped: number; loadOn?: number }, h = H): Changes {
  const start = physicalStep(FALL, h);
  const arrive = physicalStep(FALL + travel(volts), h);
  const loadOn = classic.loadOn ?? classic.late;
  const row = (core: number, at: number, value: unknown): Edge => [core, at, value];
  const coreRows = [row(1, 1, rest(true)), row(start, start, decoded(true, true, load)), row(arrive, arrive, decoded(true))];
  const classicRows = [row(1, 1, rest(true))];
  if (loadOn !== classic.late) classicRows.push(row(0, classic.late, decoded(true, true)));
  classicRows.push(row(0, loadOn, decoded(true, true, load)));
  if (load !== IDLE) classicRows.push(row(0, classic.stopped, decoded(true, false, load)), row(0, classic.stopped + 1, decoded(true)));
  else classicRows.push(row(0, classic.stopped, decoded(true)));
  return { core: coreRows, classic: classicRows, lag: classic.late - start };
}

/** The steps (indices into a run's frames) at which a servo's load resistance changed from the frame before. */
function switches(frames: Frame[]): number[] {
  const at: number[] = [];
  for (let k = 1; k < frames.length; k++) if (frames[k]!.servo?.loadResistance !== frames[k - 1]!.servo?.loadResistance) at.push(k);
  return at;
}

/** The steps at which a servo's `moving` changed from the frame before. */
function moves(frames: Frame[]): number[] {
  const at: number[] = [];
  for (let k = 1; k < frames.length; k++) if (frames[k]!.servo?.moving !== frames[k - 1]!.servo?.moving) at.push(k);
  return at;
}

interface Worst {
  v: number;
  i: number;
  angle: number;
  state: string[];
  compared: number;
  where: string;
}

/**
 * Core frame `k` against classic's `k + 1`: the commanded pulse and target, `powered` and the shaft (within
 * maxSpeed * h) on every pair; levels and currents to W0, skipping a pair with a net a logic level apart, the pair that
 * straddles an edit, and the pairs within one step of a load switch on either engine.
 */
function worstAligned(run: Run, states: boolean, lag: number): Worst {
  const w: Worst = { v: 0, i: 0, angle: 0, state: [], compared: 0, where: "" };
  const near = new Set<number>();
  for (const s of switches(run.classic)) for (const d of [-2, -1, 0, 1]) near.add(s - 1 + d);
  for (const s of switches(run.core)) for (const d of [-1, 0, 1]) near.add(s + d);
  // W4AVR-42: a move that switches no load (movingCurrent 0: the moving resistor is idleR) starts and arrives on
  // step boundaries in classic, between them on the core: the same steps as a switch are skipped.
  for (const s of moves(run.classic)) for (const d of [-2, -1, 0, 1]) near.add(s - 1 + d);
  for (const s of moves(run.core)) for (const d of [-1, 0, 1]) near.add(s + d);
  for (let k = 0; k + 1 < run.core.length; k++) {
    if (run.edits.includes(k + 2) || run.edits.includes(k + 1)) continue;
    const c = run.classic[k + 1]!;
    const o = run.core[k]!;
    const cs = c.servo;
    const os = o.servo;
    if (!cs || !os) {
      if (!!cs !== !!os) w.state.push(`frame ${k}: servo state core ${!!os} classic ${!!cs}`);
      continue;
    }
    if (states) {
      if (Math.abs(os.pulseMs - cs.pulseMs) > 1e-9 && !(Number.isNaN(os.pulseMs) && Number.isNaN(cs.pulseMs))) w.state.push(`frame ${k}: pulseMs core ${os.pulseMs} classic ${cs.pulseMs}`);
    if (Math.abs(os.targetAngle - cs.targetAngle) > 1e-9) w.state.push(`frame ${k}: target core ${os.targetAngle} classic ${cs.targetAngle}`);
    if (os.powered !== cs.powered) w.state.push(`frame ${k}: powered core ${os.powered} classic ${cs.powered}`);
    }
    w.angle = Math.max(w.angle, Math.abs(os.angle - run.classic[k + lag]!.servo!.angle));
    if (near.has(k)) continue;
    if (states && os.moving !== cs.moving) w.state.push(`frame ${k}: moving core ${os.moving} classic ${cs.moving}`);
    if (Object.entries(c.netV).some(([net, want]) => Math.abs(o.netV[net]! - want) > 1)) continue;
    w.compared++;
    for (const [net, want] of Object.entries(c.netV)) {
      const r = w0V(o.netV[net]!, want);
      if (r > w.v) [w.v, w.where] = [r, `${w.where} | frame ${k} net ${net}: core ${o.netV[net]} classic ${want}`];
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      const r = w0I(o.elementI[id]!, want);
      if (r > w.i) [w.i, w.where] = [r, `${w.where} | frame ${k} I(${id}): core ${o.elementI[id]} classic ${want}`];
    }
  }
  return w;
}

function expectAligned(run: Run, edges?: Changes, maxSpeed = MAX_SPEED): Worst {
  const w = worstAligned(run, !edges, edges?.lag ?? 1);
  if (edges?.core.length) {
    expectChanges(run.core.map(record), edges.core, 0, "core: the physical steps");
    expectChanges(run.classic.map(record), edges.classic, 1, "classic: its recorded steps");
  }
  expect(w.state.slice(0, 5)).toEqual([]);
  expect(w.angle).toBeLessThanOrEqual(maxSpeed * run.h + 1e-9);
  expect(w.compared).toBeGreaterThan(run.core.length / 2);
  expect(w.v, w.where).toBeLessThanOrEqual(1);
  expect(w.i, w.where).toBeLessThanOrEqual(1);
  return w;
}

/**
 * The same load switches on both engines, the core's never after classic's and at most two steps before (measured on
 * servo_precision: two, at the start of the move and at its arrival; a switch made by a reload lands on the same step).
 * EDGEIC5d: three at an arrival where classic's aligned frame (k + 1) still has the shaft moving. Its shaft trails the
 * core's by up to maxSpeed * h (expectAligned), so it reaches the target a step later, and switches the step after.
 */
function expectSameSwitches(run: Run): void {
  const core = switches(run.core);
  const classic = switches(run.classic);
  expect(core.length).toBe(classic.length);
  core.forEach((k, n) => expect(classic[n]! - k, `switch ${n}`).toBeGreaterThanOrEqual(0));
  core.forEach((k, n) => {
    const trailing = run.core[k]!.servo?.moving === false && run.classic[k + 1]?.servo?.moving === true;
    expect(classic[n]! - k, `switch ${n}${trailing ? " (classic's shaft still moving at the aligned frame)" : ""}`).toBeLessThanOrEqual(trailing ? 3 : 2);
  });
}

beforeAll(async () => {
  await initCore();
});

describe("a servo on a board's pin, core vs classic (W4AVR-41)", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: servo_precision's pulse decodes to classic's target; the shaft, moving and idle current match`, () => {
      const run = runBoth(servoCircuit(kind), 0.5);
      const last = run.classic.at(-1)!.servo!;
      expect(last.pulseMs).toBeCloseTo(1.5369375, 7);
      expect(last.targetAngle).toBeCloseTo(96.64875, 5);
      expect(last.angle).toBeCloseTo(96.64875, 5);
      expect(run.core.at(-2)!.servo).toMatchObject({ pulseMs: last.pulseMs, targetAngle: last.targetAngle, angle: last.angle, moving: false, powered: true });
      // The shaft moved once (one switch to the moving load, one back), and the re-measured pulses' jitter never
      // switched it again: the same switches on both engines.
      expect(switches(run.classic).length).toBe(2);
      const currents = new Set(run.core.map((f) => f.elementI.SV1!.toPrecision(4)));
      expect([...currents].sort()).toEqual([...new Set(run.classic.map((f) => f.elementI.SV1!.toPrecision(4)))].sort());
      expect(Math.max(...run.core.map((f) => f.elementI.SV1!))).toBeGreaterThan(0.1); // moving: ~154 mA
      expect(run.core.at(-2)!.elementI.SV1).toBeCloseTo(run.classic.at(-1)!.elementI.SV1!, 6); // idle: ~15 mA
      const [volts, stopped] = kind === "arduino_uno" ? [4.917, 123] : [4.669, 129];
      expectAligned(run, moved(32, volts, { late: 15, stopped }));
    });

    it(`${kind}: below 4.5 V the servo is unpowered: the target decodes, the shaft holds, the load stays idle, as classic`, () => {
      const run = runBoth(servoCircuit(kind, { supplyV: 4 }), 0.2);
      const last = run.classic.at(-1)!.servo!;
      expect(last).toMatchObject({ powered: false, moving: false });
      expect(last.targetAngle).toBeCloseTo(96.64875, 5);
      expect(Math.abs(last.angle - last.targetAngle)).toBeGreaterThan(1);
      expect(switches(run.classic)).toEqual([]);
      expect(switches(run.core)).toEqual([]);
      expect(run.core.at(-2)!.elementI.SV1).toBeCloseTo(4 / 330, 6);
      expectAligned(run, held(false));
    });

    it(`${kind}: miswired (SIG on a pin the sketch never drives, or VPLUS on a dead 0 V rail), nothing moves, as classic`, () => {
      for (const [c, edges] of [[servoCircuit(kind, { sig: "d8" }), UNDRIVEN], [servoCircuit(kind, { supplyV: 0 }), LOGIC_OFF]] as const) {
        const run = runBoth(c, 0.1);
        expect(switches(run.classic)).toEqual([]);
        expect(switches(run.core)).toEqual([]);
        expect(run.classic.at(-1)!.servo?.moving ?? false).toBe(false);
        expectAligned(run, edges);
      }
    });
  }

  it("the shaft is carried across a reload, and a supply restored after an outage moves it, as classic", () => {
    // Powered at 4 V (below 4.5: holds), then a reload to 5 V moves the shaft to the decoded target; a reload that adds
    // a resistor mid-move keeps the shaft where it was on both engines.
    const run = runBoth(servoCircuit("arduino_uno", { supplyV: 4 }), 0.3, [
      { at: 1000, circuit: servoCircuit("arduino_uno", { supplyV: 5 }) },
      { at: 1005, circuit: servoCircuit("arduino_uno", { supplyV: 5, extra: true }) },
    ]);
    expect(run.classic[998]!.servo).toMatchObject({ powered: false });
    expect(run.classic.at(-1)!.servo).toMatchObject({ powered: true, moving: false });
    expect(run.classic.at(-1)!.servo!.angle).toBeCloseTo(96.64875, 5);
    expect(switches(run.classic).length).toBe(2);
    // Across the second reload the shaft keeps moving from where it was: no jump on either engine.
    for (const frames of [run.classic, run.core]) {
      const step = Math.abs(frames[1004]!.servo!.angle - frames[1003]!.servo!.angle);
      expect(step).toBeLessThanOrEqual(MAX_SPEED * H * 1.6);
    }
    expectSameSwitches(run);
    // The pulse is decoded unpowered on the fall's step, and the supply comes back with the edit at step 1000. The
    // move's own steps are not a drive's, so they stay with expectSameSwitches above.
    const power = (f: Frame): string => JSON.stringify(f.servo && [f.servo.pulseMs, f.servo.targetAngle, f.servo.powered]);
    const restored: Edge[] = [[1, 1, [null, 90, false]], [physicalStep(FALL), 15, [1.5369375, 96.64875, false]], [1000, 1000, [1.5369375, 96.64875, true]]];
    expectChanges(run.core.map(power), restored, 0, "core: the physical steps");
    expectChanges(run.classic.map(power), restored, 1, "classic: its recorded steps");
    // MEMLOSS2 14b (a): at 4 V the servo's logic is on (it decoded) and holds the target, so the move starts the moment
    // the supply allows: the edit at step 1000, t0 = step 999's end. 6.64875 deg at 625 deg/s (5 V) is 10.638 ms, 106.38
    // steps from t0: the shaft is still moving at step 1105's end and arrives inside step 1106. Classic's recorded
    // steps are the same (its move also starts on step 1000).
    const arrival = (frames: Frame[]): number => frames.findIndex((f, k) => k >= 999 && f.servo!.moving === false) + 1;
    expect(run.core[998]!.servo).toMatchObject({ moving: false, angle: 90 });
    expect(run.core[999]!.servo).toMatchObject({ moving: true });
    expect(run.core[999]!.servo!.angle).toBeCloseTo(90 + 625 * H, 9);
    expect(arrival(run.core)).toBe(1106);
    expect(arrival(run.classic)).toBe(1106);
    expectAligned(run, { ...both([]), lag: 0 });
  });

  it("MEMLOSS2 14b (b): a supply below the servo's logic level loses the target; it moves on the first complete pulse after the return", () => {
    // 4 V decodes the target (the shaft holds below 4.5 V); 2 V at step 500 is below LOGIC_OFF_V (3 V, an estimate:
    // no datasheet for the catalog servo's control IC): the target is lost. 5 V returns at step 1000 (t0); a pulse
    // whose rise came before t0 is not complete, so the target comes back at the fall of the first pulse that rises
    // after t0, and the shaft arrives 6.64875 / 625 s = 10.638 ms (170,200 cycles) after that fall.
    const run = runBoth(servoCircuit("arduino_uno", { supplyV: 4 }), 0.14, [
      { at: 500, circuit: servoCircuit("arduino_uno", { supplyV: 2 }) },
      { at: 1000, circuit: servoCircuit("arduino_uno", { supplyV: 5 }) },
    ]);
    const drives = traceDrives(HEX, 0.14);
    const t0 = 999 * 1600 + Math.ceil(AVR_START_UP_CYCLES / 1600) * 1600 - AVR_START_UP_CYCLES;
    let n = 0;
    while (drives("B1", "rise", n) < t0) n++;
    const fall = drives("B1", "fall", n);
    const start = physicalStep(fall);
    const arrive = physicalStep(fall + travel(5));
    // From the sketch's own timing: the first pulse rising after t0 falls in step 1138; the shaft arrives in step 1244.
    expect([start, arrive]).toEqual([1138, 1244]);
    const lost = [null, 90, false, false, IDLE];
    expectChanges(
      run.core.map(record),
      [[1, 1, rest(false)], [physicalStep(FALL), 0, decoded(false)], [500, 0, lost], [1000, 0, [null, 90, true, false, IDLE]], [start, 0, decoded(true, true, 32)], [arrive, 0, decoded(true)]],
      0,
      "core: the physical steps",
    );
    // Classic keeps the target through 2 V (its frozen model: no logic level), so it moves from step 1000 and arrives
    // inside step 1106 (shown over at 1106 with the load still on, idle at 1107): its recorded steps.
    expectChanges(
      run.classic.map(record),
      [[1, 1, rest(false)], [0, 15, decoded(false)], [0, 1000, decoded(true, true, 32)], [0, 1106, decoded(true, false, 32)], [0, 1107, decoded(true)]],
      1,
      "classic: its recorded steps",
    );
  });

  it("SIG on no board pin, or on two boards' pins, declines (topology:servo-sig), where classic runs it", () => {
    const reasons = (c: SimCircuit): string[] => {
      const core = new CoreEngine();
      try {
        core.load(c, KINDS);
        return [];
      } catch (error) {
        return error instanceof CoreUnsupportedError ? [...error.reasons] : [String(error)];
      } finally {
        core.dispose();
      }
    };
    const onSource = servoCircuit("arduino_uno", { sig: null, supplyV: 5 });
    onSource.components.push({ id: "VG", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 0 } } as Part);
    onSource.wires.push(wire("VG", "pos", "SV1", "sig"), wire("VG", "neg", "U1", "gnd"));
    const twoBoards = servoCircuit("arduino_uno");
    twoBoards.components.push(board("U2", "arduino_uno"));
    twoBoards.wires.push(wire("U2", "gnd", "G", "gnd"), wire("U2", "d9", "SV1", "sig"));
    for (const c of [onSource, twoBoards]) {
      const classic = new SimEngine();
      classic.load(c);
      for (let i = 0; i < 10; i++) classic.step(H);
      expect(classic.getServoState("SV1")).toBeDefined();
      expect(reasons(c)).toEqual(["topology:servo-sig:SV1"]);
    }
  });
});

describe("W4AVR-42: the servo's load, its moves at the run's h and its unpowered draw, core vs classic", () => {
  // Classic servoLoadResistance stamps ONE resistor: max(0.1, nominal / movingCurrent) while the shaft moves powered,
  // idleR otherwise and with no moving current. Under ~14.5 mA (4.8 V) the moving resistor is above idleR's 330 ohm,
  // which the core once stamped as the idle load plus a negative conductance.
  for (const movingCurrent of [0.01, 0, undefined]) {
    it(`movingCurrent ${movingCurrent ?? "default (0.15 A)"}: classic's one resistor, moving and idle`, () => {
      const params = movingCurrent === undefined ? {} : { movingCurrent };
      const run = runBoth(servoCircuit("arduino_uno", { params }), 0.05);
      const loads = (frames: Frame[]): number[] => [...new Set(frames.map((f) => f.servo!.loadResistance))].sort((a, b) => a - b);
      expect(loads(run.core)).toEqual(loads(run.classic));
      expect(switches(run.classic).length).toBe(movingCurrent === 0 ? 0 : 2);
      // Mid-move (the shaft travels from step ~17 to ~125): the moving draw, core frame k against classic k + 1.
      const want = run.classic[61]!.elementI.SV1!;
      const supply = run.classic[61]!.servo!.supplyVoltage;
      const r = movingCurrent === undefined ? 4.8 / 0.15 : movingCurrent === 0 ? 330 : 4.8 / movingCurrent;
      expect(want).toBeCloseTo(supply / r, 6);
      expect(w0I(run.core[60]!.elementI.SV1!, want)).toBeLessThanOrEqual(1);
      const [load, volts, stopped] = movingCurrent === undefined ? [32, 4.917, 123] : movingCurrent === 0 ? [330, 4.975, 122] : [480, 4.977, 122];
      expectAligned(run, moved(load, volts, { late: 15, stopped }));
    });
  }

  // MEMLOSS2 14a: the shaft moves at its rated speed and never snaps, so a fast move switches the moving load on both
  // engines for as long as physics says, however short. servo_precision's first move is 96.64875 - 90 = 6.64875 deg,
  // run under the 32 ohm moving load at 4.917 V, so at fast x 4.917 / 4.8 deg/s:
  //   45,000 deg/s -> 46,097 deg/s: 6.64875 / 46,097 = 144.2 us. At h 2e-4 the fall is 38 us before step 7's end, so the
  //     shaft is at most 46,097 x 38e-6 = 1.75 deg along there (classic 91.7546 deg) and arrives 106 us into step 8:
  //     the core loads on step 7 and drops it on step 8; classic decodes and loads at 7, is over at 8, idles at 9.
  //   90,000 deg/s -> 92,194 deg/s: 6.64875 / 92,194 = 72.1 us, past the fall's 5e-5 step: the core loads on the fall's
  //     step and drops it on the next; classic decodes at 32, loads (over) at 33, idles at 34.
  // Classic's recorded steps carry the ruled limit: drives at most one step late; a servo's load switch can follow one
  // step after that.
  for (const [h, fast, classicLate, loadsLate] of [
    [2e-4, 45_000, 7, false],
    [5e-5, 90_000, 32, true],
  ] as const) {
    it(`h ${h}: servo_precision's move and its pulses' jitter switch the load as classic's`, () => {
      const run = runBoth(servoCircuit("arduino_uno"), 0.1, [], h);
      expect(switches(run.classic).length).toBe(2);
      // At 5e-5 the fall is past classic's 16 steps: it decodes a step late, and loads a step after that.
      const classic = h === 2e-4 ? { late: 7, stopped: 61 } : { late: 32, loadOn: 33, stopped: 248 };
      expectAligned(run, moved(32, 4.917, classic, h));
    });

    it(`h ${h}: at ${fast} deg/s the move runs ${Math.round(((96.64875 - 90) / ((fast * 4.917) / 4.8)) * 1e7) / 10} us at rated speed, switching the load, never snapped`, () => {
      const run = runBoth(servoCircuit("arduino_uno", { params: { maxSpeedDegPerSecond: fast } }), 0.05, [], h);
      expect(switches(run.classic).length).toBe(2);
      expect(switches(run.core).length).toBe(2);
      expect(run.core.at(-2)!.servo!.angle).toBeCloseTo(run.classic.at(-1)!.servo!.angle, 9);
      const start = physicalStep(FALL, h);
      const arrive = physicalStep(FALL + Math.round(((96.64875 - 90) / ((fast * 4.917) / 4.8)) * 16e6), h);
      expect(arrive).toBe(start + 1);
      expectAligned(
        run,
        {
          core: [[1, 1, rest(true)], [start, 0, decoded(true, true, 32)], [arrive, 0, decoded(true)]],
          classic: [
            [0, 1, rest(true)],
            [0, classicLate, loadsLate ? decoded(true, true) : decoded(true, true, 32)],
            [0, classicLate + 1, decoded(true, false, 32)],
            [0, classicLate + 2, decoded(true)],
          ],
        },
        fast * 1.04,
      );
    });
  }

  // The servo's power window always holds: classic stamps idleR whatever the supply, the core's solve reading an
  // unpowered board part's current as 0 never applies to it.
  for (const supplyV of [0, 3, 4.4]) {
    it(`supplied at ${supplyV} V it draws classic's idle current, on every step`, () => {
      const run = runBoth(servoCircuit("arduino_uno", { supplyV }), 0.03);
      for (let k = 0; k + 1 < run.core.length; k++) {
        expect(w0I(run.core[k]!.elementI.SV1!, run.classic[k + 1]!.elementI.SV1!), `frame ${k}`).toBeLessThanOrEqual(1);
      }
      expect(run.classic.at(-1)!.elementI.SV1).toBeCloseTo(supplyV / 330, 9);
      expect(run.classic.at(-1)!.servo).toMatchObject({ powered: false, moving: false });
      expectAligned(run, supplyV < 3 ? LOGIC_OFF : held(false));
    });
  }
});
