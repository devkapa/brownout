/**
 * W4AVR-35 (W4-AVR phase 5a): the Arduino corpus on both engines, the core judged against classic (R172).
 *
 * Usage (after `pnpm run build:core`):
 *   pnpm exec tsx scripts/perf/arduino-corpus.ts [--dir <dir>] [--only <substr>] [--seconds <s>] [--h <s>] [--no-timing]
 *     [--skew-core-cycles <n>]
 *
 * Every <name>.sim.json in the corpus folder (default test/fixtures/arduino-corpus, written by arduino-corpus-gen.ts)
 * runs on classic (SimEngine.step(h)) and on the core (CoreEngine.advance to the same times) for its sidecar's
 * durationS (or --seconds), its phases applied at their times on both (the core through setParams, classic through
 * load() of the changed circuit, which keeps its boards and element state) and its `serialIn` typed into U1 on both.
 *
 * THE JUDGE (R172 (iv): classic is the reference, its one-step MCU lag excepted). GATE3L (coordinator ruling): both
 * engines are compared at the SAME step, core step k against classic step k (classic runs one step more). Where
 * classic's recorded lag ("drives at most one step late; a servo's load switch can follow one step after that")
 * makes a reading differ, the case is listed with its reason and the core is checked against the physical step:
 *   - a frame outside W0 (or a logic level apart) whose every net and current is within W0 of classic's frame k + 1
 *     (the step classic shows the core's step at) is a recorded-lag frame, counted and listed, not compared at k;
 *   - a servo decode that differs at k and equals classic's at k + 1 likewise;
 *   - every edge off the same step is listed with classic's own drive step (its pin event's cycle against its
 *     step boundaries, `physicalSteps`): the core's step, or a later one where the two instruction streams drove
 *     at different cycles, and how many steps after its drive classic shows it.
 * No bound is wider than before; the frames that are neither go through the rules below. Per board:
 *   - every net voltage within W0 (100 uV + 1e-3 |v|) and every element current within 1 nA + 1e-3 |i|, over the
 *     aligned frames; a frame where some net sits a logic level (1 V) apart is skipped and counted (an input-answering
 *     edge can land in the same step on both, boards-classic.test.ts), and the skipped frames must stay within two
 *     per edge;
 *   - every board-pin net's 2.5 V crossings: the same number, classic index - core index in {0, 1, 2} (the window
 *     kept from the one-step-lag judge; aligned is 0 now, and every edge off 0 is listed as above);
 *   - the serial output text and the bus events (without their time: `t` and `cycle`) equal, each event's time within
 *     2 h (a sketch that polls a changing input runs at a phase a few cycles apart on the two engines: the core reads
 *     at the read's own cycle, classic at its step boundary);
 *   - the display state (getDisplayState) equal at every 0.1 s and at the end;
 *   - W4AVR-41, a servo on a board pin (getServoState, aligned the same way): the decoded pulse and target equal,
 *     `powered` equal, the shaft within maxSpeed * h (the core moves it from the fall's instant, classic from the
 *     start of the step); the frames within one step of a servo load switch on either engine (the core switches at
 *     the instant the move starts or arrives, classic on a later step: two steps apart, aligned one) are skipped
 *     for levels and currents as at a logic edge, and counted apart: at most four per switch, the same number of
 *     switches on both engines, each core switch zero to two steps before classic's.
 * IDENTICAL: every reading bit-equal at the same step, every edge at the same step, no recorded-lag case; AGREES: all of the above within
 * bounds; FAIL: anything else (or a load that throws on one engine only). DECLINED: the core declines the circuit
 * (a kind it does not implement; the sidecar's status "core-declined" says so, else a decline FAILs), shown with its
 * message. One line per board, then the timing table (ms of wall time
 * per simulated second: classic step(h), the core at the same h, and the core alone at 1/60 s frames).
 * Exit 0 when no board FAILs. Not shipped: scripts/ is outside the package `files` list.
 *
 * EDGEIC5 (2026-12, coordinator ruling 2026-12-13): on both engines every board runs its first cycle AVR_START_UP_S
 * (16K CK + 14 CK + 65 ms = 66.024875 ms, ATmega328/P Atmel-42735B Table 13-4 p.52 on the boards' 0xFF low fuse)
 * after power-up or reset, and a 28C16/28C256 takes no write in its 5 ms VCC power-on delay. Every sketch's timeline
 * therefore sits ~66 ms later than before this change, on both engines together: intended and datasheet-backed, so
 * the verdicts must stay AGREES, while identity.ts against a pre-EDGEIC5 build DIFFERS on these boards by design.
 *
 * EDGEIC5d (orchestrator ruling, R172 lag): classic's last instruction of a step can run a cycle or more past the
 * step's boundary cycle, and its frame shows the drive after it; the core shows only edges at or before the boundary.
 * Where a pin's crossings fail the rules above, classic's pin events (each with its cycle) are regrouped by the step
 * they would show in had classic cut at the boundary (overrunExcuse); when that alone makes the pin pass, and the
 * core's board stood at the same cycle as classic's at every step whose overrun matters (both report it), the pin is
 * recorded as R172 lag with the cycles (the verdict is AGREES, never IDENTICAL). Anything else still FAILs.
 * `--skew-core-cycles <n>` adds n to the core's reported cycle: the fail-first hook (n = 1 must FAIL such a board).
 */
import fs from "node:fs";
import { createRequire } from "node:module";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { setAvr8Module } from "../../src/sim/engine/mcu.js";
import { SimEngine, type ServoEngineState, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");
const argv = process.argv.slice(2);
const argOf = (name: string): string | undefined => {
  const i = argv.indexOf(`--${name}`);
  return i >= 0 ? argv[i + 1] : undefined;
};
const DIR = path.resolve(argOf("dir") ?? path.join(repoRoot, "test", "fixtures", "arduino-corpus"));
const ONLY = argOf("only");
const SECONDS = argOf("seconds") !== undefined ? Number(argOf("seconds")) : undefined;
const H = Number(argOf("h") ?? "1e-4");
const TIMING = !argv.includes("--no-timing");
// How many of a board's recorded-lag cases its line lists (GATE3L); the count is always printed.
const LIST_LAG = Number(argOf("list-lag") ?? "3");
// The overrun excuse's fail-first hook (EDGEIC5d): adds this many cycles to every cycle the core reports, so a board
// whose core stands one cycle off classic's must FAIL where the excuse would otherwise apply. 0 in every real run.
const SKEW_CORE_CYCLES = Number(argOf("skew-core-cycles") ?? "0");

interface Phase { set?: { id: string; params: Record<string, number | string> }[]; durationS: number }
interface Sidecar { status?: string; durationS?: number; phases?: Phase[]; serialIn?: { t: number; text: string }[]; note?: string }
type Frame = { netV: Record<string, number>; elementI: Record<string, number>; servos?: (ServoEngineState | undefined)[] };
type BusEvent = { t: number } & Record<string, unknown>;

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));
/** An event's content: its time (`t`, and `cycle`, the same instant in board cycles) is judged apart, within 2 h. */
const eventKey = (e: object): string => JSON.stringify(Object.fromEntries(Object.entries(e).filter(([k]) => k !== "t" && k !== "cycle").sort(([a], [b]) => a.localeCompare(b))));

function withOverrides(circuit: SimCircuit, set: Phase["set"]): SimCircuit {
  const next = structuredClone(circuit);
  for (const o of set ?? []) {
    const c = next.components.find((x) => x.id === o.id);
    if (c) c.params = { ...c.params, ...o.params };
  }
  return next;
}

/** Step index (1-based, the step that ENDS at the time) -> the work due right after it. */
function schedule(sidecar: Sidecar, steps: number): Map<number, { set?: Phase["set"]; serial?: string }[]> {
  const out = new Map<number, { set?: Phase["set"]; serial?: string }[]>();
  const add = (t: number, item: { set?: Phase["set"]; serial?: string }): void => {
    const k = Math.round(t / H);
    if (k <= 0 || k >= steps) return;
    out.set(k, [...(out.get(k) ?? []), item]);
  };
  let at = 0;
  (sidecar.phases ?? []).forEach((phase, i) => {
    if (i > 0 && phase.set) add(at, { set: phase.set });
    at += phase.durationS;
  });
  for (const s of sidecar.serialIn ?? []) add(s.t, { serial: s.text });
  return out;
}

interface Result {
  name: string;
  board: string;
  verdict: "IDENTICAL" | "AGREES" | "FAIL" | "DECLINED";
  detail: string;
  classicMs?: number;
  coreMs?: number;
  core60Ms?: number;
}

// The parts of classic's ArduinoMcu the overrun excuse reads (its CPU's cycle count, the cycles it still owes).
type ClassicBoard = {
  getStepPinEvents(): readonly { pin: string; level: 0 | 1 | null; cycle: number }[];
  cpu: { cycles: number };
  _cyclesOwed: number;
};

/**
 * EDGEIC5d (orchestrator ruling): a pin's crossings that differ from the core's only because classic's last
 * instruction of a step ran past the step's boundary cycle. Classic step k's frame shows its drive after that
 * instruction; the core shows only the edges at or before the boundary, so an edge in the overrun (boundary, standing
 * cycle] shows a step later on the core. From classic's events (cycle and step) the drive is regrouped by the step
 * each would show in had classic cut at the boundary; the drive changes that regrouping removes must be crossings
 * classic showed, and the ones it adds are added. Every step whose overrun matters must have the core standing at the
 * same cycle as classic (same instruction stream, so the same edge cycles), or the excuse is refused with the cycles.
 * Returns the regrouped classic crossings and one record per overrun edge, or why it does not apply.
 */
function overrunExcuse(
  pin: string,
  events: readonly { k: number; cycle: number; level: 0 | 1 | null }[],
  stepCycles: ReadonlyMap<number, { end: number; classic: number; core?: number }>,
  classicK: readonly number[],
): { classicK: number[]; records: string[] } | string {
  const changes = (shown: (ev: { k: number; cycle: number }) => number): Set<number> => {
    const at = new Set<number>();
    let level: 0 | 1 | null = 0;
    for (let i = 0; i < events.length;) {
      const k = shown(events[i]!);
      const before: 0 | 1 | null = level;
      while (i < events.length && shown(events[i]!) === k) level = events[i++]!.level;
      if (level !== before) at.add(k);
    }
    return at;
  };
  const boundaryOf = (ev: { k: number; cycle: number }): number => {
    const sc = stepCycles.get(ev.k);
    return sc && ev.cycle > sc.end ? ev.k + 1 : ev.k;
  };
  const actual = changes((ev) => ev.k);
  const cut = changes(boundaryOf);
  const removed = [...actual].filter((k) => !cut.has(k)).map((k) => k + 1);
  const added = [...cut].filter((k) => !actual.has(k)).map((k) => k + 1);
  if (removed.length === 0 && added.length === 0) return `${pin}: no classic overrun edge explains it`;
  // An overrun edge of step k shows at classic frame k + 1 and, cut at the boundary, at k + 2.
  const moved = new Set([...removed, ...added]);
  const records: string[] = [];
  for (const ev of events) {
    const sc = stepCycles.get(ev.k);
    if (!sc || ev.cycle <= sc.end || !(moved.has(ev.k + 1) || moved.has(ev.k + 2))) continue;
    if (sc.core !== sc.classic) return `${pin}: overrun edge at cycle ${ev.cycle} (step ${ev.k}, boundary ${sc.end}) but the core stands at ${sc.core}, classic at ${sc.classic}`;
    records.push(`${pin} ${ev.level === null ? "z" : ev.level ? "rise" : "fall"} at cycle ${ev.cycle} > boundary ${sc.end} (step ${ev.k}, ${(ev.k * H).toFixed(4)} s; both stood at ${sc.classic})`);
  }
  const out = [...classicK];
  for (const k of removed) {
    const i = out.indexOf(k);
    if (i < 0) return `${pin}: overrun regrouping removes a crossing at step ${k} classic did not show`;
    out.splice(i, 1);
  }
  out.push(...added);
  out.sort((a, b) => a - b);
  return { classicK: out, records };
}

/**
 * GATE3L: the steps a pin's drive changed in physically, from classic's pin events (level and cycle): each event in
 * the first step whose boundary cycle reaches it (`stepEnd[k]`, classic's boundary after step k).
 */
/** A board's recorded-lag cases as its line lists them: every case past the one-step lag, then LIST_LAG edges and frames. */
function listLag(cases: readonly string[]): string {
  const past = cases.filter((c) => c.includes("PAST"));
  const edges = cases.filter((c) => !c.includes("PAST") && !c.startsWith("frame")).slice(0, LIST_LAG);
  const frames = cases.filter((c) => c.startsWith("frame")).slice(0, LIST_LAG);
  return [...past, ...edges, ...frames].join("; ");
}

function physicalSteps(events: readonly { k: number; cycle: number; level: 0 | 1 | null }[], stepEnd: readonly number[]): Map<number, 0 | 1 | null> {
  const at = new Map<number, 0 | 1 | null>();
  const stepOf = (ev: { k: number; cycle: number }): number => {
    let j = ev.k;
    while (j < stepEnd.length - 1 && !(stepEnd[j]! >= ev.cycle)) j++;
    return j;
  };
  let level: 0 | 1 | null = 0;
  for (let i = 0; i < events.length;) {
    const j = stepOf(events[i]!);
    const before: 0 | 1 | null = level;
    while (i < events.length && stepOf(events[i]!) === j) level = events[i++]!.level;
    if (level !== before) at.set(j, level);
  }
  return at;
}

function judge(name: string, circuit0: SimCircuit, sidecar: Sidecar): Result {
  const board = circuit0.components.find((c) => c.kind === "arduino_uno" || c.kind === "arduino_nano")!;
  const seconds = SECONDS ?? sidecar.durationS ?? 2;
  const steps = Math.round(seconds / H);
  const phase0 = sidecar.phases?.[0]?.set;
  let circuit = withOverrides(circuit0, phase0);
  const core = new CoreEngine();
  try {
    // W4AVR-42: the core told the run's h (a servo snaps a move one classic step finishes).
    core.load(circuit, undefined, { stepS: H });
  } catch (err) {
    const msg = (err instanceof Error ? err.message : String(err)).split("\n")[0]!.slice(0, 160);
    // Only a decline the sidecar promises (a kind the core does not implement yet) is not a failure.
    return { name, board: board.kind, verdict: sidecar.status === "core-declined" ? "DECLINED" : "FAIL", detail: `core declined: ${msg}` };
  }
  const classic = new SimEngine();
  classic.load(circuit);
  const pinNets = new Map<string, string>();
  for (const pin of board.pins) {
    if (!/^(d\d+|a\d)$/.test(pin.id)) continue;
    const net = core.getNetIdForPin(board.id, pin.id);
    if (net !== undefined && net !== null && ![...pinNets.values()].includes(String(net))) pinNets.set(pin.id, String(net));
  }
  const work = schedule(sidecar, steps);
  let tClassic = 0;
  let tCore = 0;
  const serial = { classic: "", core: "" };
  const bus = { classic: [] as BusEvent[], core: [] as BusEvent[] };
  const edges = new Map<string, { classic: number[]; core: number[]; level: { classic: boolean; core: boolean } }>();
  for (const [pin] of pinNets) edges.set(pin, { classic: [], core: [], level: { classic: false, core: false } });
  const displays = { classic: [] as string[], core: [] as string[] };
  let worstV = 0;
  let worstI = 0;
  let whereV = "";
  let whereI = "";
  let bitEqual = true;
  let compared = 0;
  let skipped = 0;
  // GATE3L (coordinator ruling): both engines are judged at the SAME step. Classic's frames are kept one step
  // further (classic runs steps + 1) so a reading its recorded lag moves can be checked against the step it shows.
  const classicAt: Frame[] = [];
  // W4AVR-41: the servos (getServoState on both engines). Their frames are judged after the run, once every load
  // switch is known, so a pair can be skipped for a switch on either side of it.
  const servos = circuit0.components.filter((c) => c.kind === "servo").map((c) => ({ id: c.id, maxSpeed: Number(c.params?.maxSpeedDegPerSecond ?? 600) }));
  const servoStates = (engine: SimEngine | CoreEngine): (ServoEngineState | undefined)[] => servos.map((sv) => {
    const st = engine.getServoState(sv.id);
    return st ? { ...st } : undefined;
  });
  const pairs: { k: number; c: Frame; o: Frame }[] = [];
  const coreAt: Frame[] = [];
  const drain = (side: "classic" | "core", engine: SimEngine | CoreEngine): void => {
    const out = engine.drainSerialOutput();
    serial[side] += out[board.id] ?? "";
    for (const e of engine.drainMcuBusEvents()[board.id] ?? []) bus[side].push(e as BusEvent);
  };
  const crossings = (side: "classic" | "core", netV: Record<string, number>, k: number): void => {
    for (const [pin, net] of pinNets) {
      const e = edges.get(pin)!;
      const high = (netV[net] ?? 0) > 2.5;
      if (high !== e.level[side]) e[side].push(k);
      e.level[side] = high;
    }
  };
  // W4AVR-36: the edges the board drove, counted from classic's per-step pin events. A pulse inside one step (a
  // shiftOut or digitalWrite HIGH/LOW clock, a few us) never shows as a crossing of the sampled frames, yet a clocked
  // IC it drives moves, so it earns the same frame allowance as an edge the frames do show.
  const drivenPins = new Set(pinNets.keys());
  const driven = new Map<string, 0 | 1>();
  let drivenEdges = 0;
  // EDGEIC5d, classic's overrun (R172 lag): classic's last instruction of a step can run a few cycles past the step's
  // boundary cycle, and its frames show the drive as it stands after that instruction, where the core shows only the
  // edges at or before the boundary. Every judged pin's events with their cycles and classic step, every classic
  // step's boundary and standing cycle, and the core's standing cycle at each step that had an edge past its boundary.
  const pinEvents = new Map<string, { k: number; cycle: number; level: 0 | 1 | null }[]>();
  for (const pin of drivenPins) pinEvents.set(pin, []);
  const stepCycles = new Map<number, { end: number; classic: number; core?: number }>();
  // GATE3L: every classic step's boundary cycle, so a lagged edge can be put at its physical step (the step whose
  // boundary first reaches the cycle of the drive change classic recorded).
  const stepEnd: number[] = [];
  for (let k = 1; k <= steps + 1; k++) {
    let t0 = performance.now();
    classic.step(H);
    tClassic += performance.now() - t0;
    const mcu = (classic as unknown as { state: { arduinos: Map<string, ClassicBoard> } }).state.arduinos.get(board.id);
    let overran = false;
    // The step's boundary cycle: the step ran `cycles - begin` of floor(owed) + frac owed, so what it owes now is
    // (end - cycles) + frac, and floor of that is end - cycles exactly.
    const end = mcu ? mcu.cpu.cycles + Math.floor(mcu._cyclesOwed) : 0;
    for (const ev of mcu?.getStepPinEvents() ?? []) {
      if (!drivenPins.has(ev.pin)) continue;
      pinEvents.get(ev.pin)!.push({ k, cycle: ev.cycle, level: ev.level });
      if (ev.cycle > end) overran = true;
      if (ev.level === null) continue;
      if ((driven.get(ev.pin) ?? 0) !== ev.level) drivenEdges++;
      driven.set(ev.pin, ev.level);
    }
    if (overran && mcu) stepCycles.set(k, { end, classic: mcu.cpu.cycles });
    stepEnd[k] = end;
    const c: Frame = { netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() }, servos: servos.length ? servoStates(classic) : undefined };
    drain("classic", classic);
    crossings("classic", c.netV, k);
    classicAt[k] = c;
    if (k % 1000 === 0 || k === steps + 1) displays.classic.push(JSON.stringify(classic.getDisplayState()));
    if (k > steps) break;
    t0 = performance.now();
    core.advance(k * H);
    tCore += performance.now() - t0;
    const o: Frame = { netV: { ...core.getNetV() }, elementI: { ...core.getElementI() }, servos: servos.length ? servoStates(core) : undefined };
    coreAt[k] = o;
    pairs.push({ k, c, o });
    const sc = stepCycles.get(k);
    if (sc) sc.core = (core.mcuDebugSnapshot(board.id)?.cycles ?? NaN) + SKEW_CORE_CYCLES;
    drain("core", core);
    crossings("core", o.netV, k);
    if ((k + 1) % 1000 === 0 || k === steps) displays.core.push(JSON.stringify(core.getDisplayState()));
    for (const item of work.get(k) ?? []) {
      if (item.set) {
        circuit = withOverrides(circuit, item.set);
        core.setParams(item.set.map((s) => ({ componentId: s.id, params: s.params })));
        classic.load(circuit);
      }
      if (item.serial !== undefined) {
        core.writeSerialInput(board.id, item.serial);
        classic.writeSerialInput(board.id, item.serial);
      }
    }
  }
  // The servos' load switches (a change of loadResistance from the step before), per servo, on each engine, as step
  // numbers (GATE3L: a core frame is paired with the classic frame of the same step).
  const problems: string[] = [];
  // GATE3L, classic's recorded lag (R172 (iv): "drives at most one step late; a servo's load switch can follow one
  // step after that"): a same-step reading that differs is checked against the step classic shows it at, the core
  // at k against classic at k + 1, within the SAME bounds (W0, the servo's equal decode). Each such case is listed.
  const lagCases: string[] = [];
  let lagFrames = 0;
  let lagServo = 0;
  const frameOut = (o: Frame, c: Frame): string | undefined => {
    for (const [net, want] of Object.entries(c.netV)) {
      const got = o.netV[net] ?? NaN;
      if (!(w0V(got, want) <= 1)) return `${net} core ${got} classic ${want}`;
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      const got = o.elementI[id] ?? NaN;
      if (!(w0I(got, want) <= 1)) return `I(${id}) core ${got} classic ${want}`;
    }
    return undefined;
  };
  const near = new Set<number>();
  let servoSwitches = 0;
  let worstAngle = 0;
  servos.forEach((sv, n) => {
    const at = { classic: [] as number[], core: [] as number[] };
    for (let p = 1; p < pairs.length; p++) {
      if (pairs[p]!.c.servos?.[n]?.loadResistance !== pairs[p - 1]!.c.servos?.[n]?.loadResistance) at.classic.push(pairs[p]!.k);
      if (pairs[p]!.o.servos?.[n]?.loadResistance !== pairs[p - 1]!.o.servos?.[n]?.loadResistance) at.core.push(pairs[p]!.k);
    }
    servoSwitches += at.classic.length;
    if (at.core.length !== at.classic.length) problems.push(`${sv.id} load switches core ${at.core.length} classic ${at.classic.length}`);
    else at.core.forEach((kc, i) => {
      const lead = at.classic[i]! - kc;
      if (lead < 0 || lead > 2) problems.push(`${sv.id} load switch ${i} at ${(kc * H).toFixed(4)} s: classic ${lead} steps later`);
    });
    for (const s of [...at.classic, ...at.core]) for (const d of [-1, 0, 1]) near.add(s + d);
    for (const { k, c, o } of pairs) {
      const want = c.servos?.[n];
      const got = o.servos?.[n];
      if (!want || !got) {
        if (!!want !== !!got && problems.length < 8) problems.push(`${sv.id} state at t=${(k * H).toFixed(4)}: core ${!!got} classic ${!!want}`);
        continue;
      }
      const same = (a: number, b: number) => Math.abs(a - b) <= 1e-9 || (Number.isNaN(a) && Number.isNaN(b));
      const decoded = (g: ServoEngineState, w: ServoEngineState) => same(g.pulseMs, w.pulseMs) && same(g.targetAngle, w.targetAngle) && g.powered === w.powered;
      if (!decoded(got, want)) {
        const next = classicAt[k + 1]?.servos?.[n];
        if (next && decoded(got, next)) {
          lagServo++;
          lagCases.push(`${sv.id} decode at t=${(k * H).toFixed(4)}: core pulse ${got.pulseMs} target ${got.targetAngle}, classic ${want.pulseMs} ${want.targetAngle}, classic at k+1 equal (classic's one-step lag)`);
        } else if (problems.length < 8) {
          problems.push(`${sv.id} at t=${(k * H).toFixed(4)}: core pulse ${got.pulseMs} target ${got.targetAngle} powered ${got.powered}, classic ${want.pulseMs} ${want.targetAngle} ${want.powered}`);
        }
      }
      worstAngle = Math.max(worstAngle, Math.abs(got.angle - want.angle));
    }
    if (worstAngle > sv.maxSpeed * H + 1e-9) problems.push(`${sv.id} shaft ${worstAngle.toFixed(4)} deg apart (allowed ${(sv.maxSpeed * H).toFixed(4)})`);
  });
  let servoSkipped = 0;
  for (const { k, c, o } of pairs) {
    if (near.has(k)) {
      servoSkipped++;
      continue;
    }
    const out = frameOut(o, c);
    if (out !== undefined) {
      // Classic's recorded lag: the core at k against classic at k + 1, every net and current within W0.
      const next = classicAt[k + 1];
      if (next && frameOut(o, next) === undefined) {
        lagFrames++;
        lagCases.push(`frame t=${(k * H).toFixed(4)}: ${out}; core = classic at k+1 within W0`);
        continue;
      }
    }
    if (Object.entries(c.netV).some(([net, want]) => Math.abs((o.netV[net] ?? NaN) - want) > 1)) {
      skipped++;
      continue;
    }
    compared++;
    for (const [net, want] of Object.entries(c.netV)) {
      const got = o.netV[net]!;
      if (!Object.is(got, want)) bitEqual = false;
      const r = w0V(got, want);
      if (!(r <= worstV)) [worstV, whereV] = [r, `t=${(k * H).toFixed(4)} ${net}: core ${got} classic ${want}`];
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      const got = o.elementI[id]!;
      if (!Object.is(got, want)) bitEqual = false;
      const r = w0I(got, want);
      if (!(r <= worstI)) [worstI, whereI] = [r, `t=${(k * H).toFixed(4)} I(${id}): core ${got} classic ${want}`];
    }
  }
  // A switch skips the pair before and after it on each engine, at most two steps apart: at most four pairs here
  // (the bound kept from the one-step-lag judge; GATE3L lists any frame past it as classic's lag or fails it).
  if (servoSkipped > 4 * servoSwitches) problems.push(`${servoSkipped} frames skipped at ${servoSwitches} servo load switches`);
  // The edges, the serial text, the bus events and the displays.
  let edgeCount = 0;
  let worstLag = 0;
  let allLagZero = true;
  // GATE3L: of the lagged edges, how many classic drove in the core's own step, and how many classic shows more than
  // one step after its own drive.
  let coreAtPhysical = 0;
  let classicPastLag = 0;
  const overrunLag: string[] = [];
  const edgeProblems = (pin: string, coreK: number[], classicK: number[]): string[] => {
    if (coreK.length !== classicK.length) {
      return [`${pin} edges core ${coreK.length} classic ${classicK.length} (first core ${coreK.slice(0, 4).map((x) => x * H)} classic ${classicK.slice(0, 4).map((x) => x * H)})`];
    }
    const out: string[] = [];
    classicK.forEach((kc, i) => {
      const lag = kc - coreK[i]!;
      if (lag < 0 || lag > 2) out.push(`${pin} edge ${i} at ${(coreK[i]! * H).toFixed(4)} s: classic ${lag} steps later`);
    });
    return out;
  };
  for (const [pin, e] of edges) {
    edgeCount += e.core.length;
    let classicK = e.classic;
    const found = edgeProblems(pin, e.core, classicK);
    if (found.length > 0) {
      // Only classic's overrun may explain it: the crossings as classic would show them had it shown the drive at
      // each step's boundary cycle, as the core does. Anything else, or an excuse the cycles do not bear out, FAILs.
      const excused = overrunExcuse(pin, pinEvents.get(pin) ?? [], stepCycles, e.classic);
      if (typeof excused === "string" || edgeProblems(pin, e.core, excused.classicK).length > 0) {
        problems.push(...found);
        if (typeof excused === "string") problems.push(excused);
        continue;
      }
      classicK = excused.classicK;
      overrunLag.push(...excused.records);
    }
    const physical = [...physicalSteps(pinEvents.get(pin) ?? [], stepEnd)].sort((x, y) => x[0] - y[0]);
    classicK.forEach((kc, i) => {
      const lag = kc - e.core[i]!;
      if (lag !== 0) {
        allLagZero = false;
        // The physical step, from classic's own drive change (its cycle against its step boundaries): the latest one
        // the same way at or before classic's crossing. Where it is the core's step, the core shows the edge at the physical step
        // and classic `shown` steps after it; where it is later, the two instruction streams drove at different
        // cycles (a polled input or millis() loop phase), and classic's lag is still `shown` after its own drive.
        // Edge i rises when i is even (every net starts low); a drive to hi-Z (null) matches either way.
        const j = physical.filter(([x, lv]) => x <= kc && (lv === null || lv === (i % 2 === 0 ? 1 : 0))).pop()?.[0];
        const shown = j === undefined ? NaN : kc - j;
        const where = j === undefined ? "no drive change of classic's (an input pin)"
          : `classic drives in step ${j} (${j === e.core[i]! ? "the core's step" : `${j - e.core[i]!} after the core's`}) and shows it ${shown} later${shown > 1 ? " (PAST its recorded one-step lag)" : ""}`;
        if (shown > 1) classicPastLag++;
        if (j === e.core[i]!) coreAtPhysical++;
        lagCases.push(`${pin} edge ${i} at ${(e.core[i]! * H).toFixed(4)} s: classic ${lag} step(s) later; ${where}`);
      }
      if (Math.abs(lag) > worstLag) worstLag = Math.abs(lag);
    });
  }
  if (serial.core !== serial.classic) problems.push(`serial core ${JSON.stringify(serial.core.slice(0, 60))} classic ${JSON.stringify(serial.classic.slice(0, 60))}`);
  const keys = { core: bus.core.map(eventKey), classic: bus.classic.map(eventKey) };
  let worstBusDt = 0;
  if (keys.core.length !== keys.classic.length || keys.core.some((x, i) => x !== keys.classic[i])) {
    const i = keys.core.findIndex((x, j) => x !== keys.classic[j]);
    problems.push(`bus events core ${keys.core.length} classic ${keys.classic.length}, first difference #${i}: core ${keys.core[i]} classic ${keys.classic[i]}`);
  } else {
    bus.core.forEach((e, i) => (worstBusDt = Math.max(worstBusDt, Math.abs(e.t - bus.classic[i]!.t))));
    if (worstBusDt > 2 * H) problems.push(`bus event time off by ${(worstBusDt * 1e6).toFixed(1)} us`);
  }
  const displayDiff = displays.core.findIndex((d, i) => d !== displays.classic[i]);
  if (displays.core.length !== displays.classic.length || displayDiff >= 0) problems.push(`display state differs at reading ${displayDiff}: core ${displays.core[displayDiff]?.slice(0, 80)} classic ${displays.classic[displayDiff]?.slice(0, 80)}`);
  if (worstV > 1) problems.push(`V ${worstV.toFixed(2)} W0 (${whereV})`);
  if (worstI > 1) problems.push(`I ${worstI.toFixed(2)} W0 (${whereI})`);
  const allowance = Math.max(edgeCount, drivenEdges);
  if (skipped > 2 * allowance + 2) problems.push(`${skipped} frames a logic level apart (edges ${edgeCount}, driven ${drivenEdges})`);
  const verdict = problems.length > 0 ? "FAIL" : overrunLag.length === 0 && lagCases.length === 0 && bitEqual && allLagZero && skipped === 0 && servoSkipped === 0 && worstAngle === 0 && worstBusDt === 0 ? "IDENTICAL" : "AGREES";
  const figures = `V ${worstV.toFixed(3)} W0, I ${worstI.toFixed(3)} W0, edges ${edgeCount} (worst ${worstLag} step(s) apart), driven ${drivenEdges}, skipped ${skipped}/${compared + skipped}, serial ${serial.core.length} B, bus ${bus.core.length} (dt ${(worstBusDt * 1e6).toFixed(1)} us), displays ${displays.core.length}${servos.length ? `, servo switches ${servoSwitches} (skipped ${servoSkipped}), shaft ${worstAngle.toFixed(4)} deg` : ""}`;
  const lagNote = (overrunLag.length ? ` | R172 lag, classic's overrun: ${overrunLag.length} edge(s): ${overrunLag.slice(0, 3).join("; ")}` : "")
    + (lagCases.length ? ` | classic's recorded lag: ${lagCases.length} case(s) (${lagFrames} frame(s), ${lagServo} servo decode(s), ${lagCases.length - lagFrames - lagServo} edge(s): ${coreAtPhysical} at classic's drive step, ${classicPastLag} shown past one step): ${listLag(lagCases)}` : "");
  const detail = verdict === "FAIL" ? `${problems.slice(0, 4).join("; ")} | ${figures}` : `${figures}${worstV > 0 ? ` | worst V ${whereV}` : ""}${lagNote}`;
  const result: Result = { name, board: board.kind, verdict, detail, classicMs: tClassic / seconds, coreMs: tCore / seconds };
  if (TIMING) {
    // The core alone, as an app frame loop would run it (1/60 s frames), the same phases and serial input.
    const app = new CoreEngine();
    let c2 = withOverrides(circuit0, phase0);
    app.load(c2, undefined, { stepS: H });
    const t0 = performance.now();
    const frames = Math.round(seconds * 60);
    const times = [...work.keys()].sort((a, b) => a - b);
    let next = 0;
    for (let f = 1; f <= frames; f++) {
      const t = (f / 60);
      while (next < times.length && times[next]! * H <= t) {
        app.advance(times[next]! * H);
        for (const item of work.get(times[next]!)!) {
          if (item.set) {
            c2 = withOverrides(c2, item.set);
            app.setParams(item.set.map((s) => ({ componentId: s.id, params: s.params })));
          }
          if (item.serial !== undefined) app.writeSerialInput(board.id, item.serial);
        }
        next++;
      }
      app.advance(t);
      app.getNetV();
      app.drainSerialOutput();
    }
    result.core60Ms = (performance.now() - t0) / seconds;
  }
  return result;
}

async function main(): Promise<void> {
  await initCore();
  setAvr8Module(createRequire(path.join(repoRoot, "package.json"))("avr8js"));
  const files = fs.readdirSync(DIR).filter((f) => f.endsWith(".sim.json")).sort().filter((f) => ONLY === undefined || f.includes(ONLY));
  const results: Result[] = [];
  for (const file of files) {
    const name = file.replace(/\.sim\.json$/, "");
    const circuit = JSON.parse(fs.readFileSync(path.join(DIR, file), "utf8")) as SimCircuit;
    const sidecarPath = path.join(DIR, `${name}.expected.json`);
    const sidecar = fs.existsSync(sidecarPath) ? (JSON.parse(fs.readFileSync(sidecarPath, "utf8")) as Sidecar) : {};
    let r: Result;
    try {
      r = judge(name, circuit, sidecar);
    } catch (err) {
      r = { name, board: "?", verdict: "FAIL", detail: `threw: ${(err instanceof Error ? err.stack ?? err.message : String(err)).split("\n").slice(0, 3).join(" / ")}` };
    }
    results.push(r);
    console.log(`${r.verdict.padEnd(9)} ${name.padEnd(22)} ${r.board.padEnd(12)} ${r.detail}`);
  }
  console.log("\nTIMING (ms of wall time per simulated second)");
  console.log(`${"board".padEnd(22)} ${"classic h".padStart(10)} ${"core h".padStart(10)} ${"core 60Hz".padStart(10)}`);
  for (const r of results) {
    if (r.classicMs === undefined) continue;
    console.log(`${r.name.padEnd(22)} ${r.classicMs.toFixed(0).padStart(10)} ${r.coreMs!.toFixed(0).padStart(10)} ${(r.core60Ms?.toFixed(1) ?? "-").padStart(10)}`);
  }
  const count = (v: Result["verdict"]): number => results.filter((r) => r.verdict === v).length;
  console.log(`\n${results.length} boards: ${count("IDENTICAL")} IDENTICAL, ${count("AGREES")} AGREES, ${count("FAIL")} FAIL, ${count("DECLINED")} DECLINED (h ${H})`);
  process.exitCode = count("FAIL") > 0 ? 1 : 0;
}

void main();
