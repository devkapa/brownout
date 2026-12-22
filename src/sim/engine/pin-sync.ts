/**
 * Keeps what a program reads in step with what it has just driven.
 *
 * The engine solves an interval, feeds each board the levels at its end, then runs the board's program over it. A
 * drive change inside that run reaches the circuit at the next solve, so a pin read a few instructions later would
 * see the circuit as it was before the change: a button matrix scanned with no wait names the wrong button. Here the
 * board's program stops at such a read until the engine's own solver has the answer. Where that answer comes from
 * depends on the wiring the pin is on (see PinIsland):
 *
 * - Contacts, resistors and diodes remember nothing. The present drives are solved once, the read takes the result,
 *   and the circuit is put back as its last interval left it. One drive pattern has one answer for the whole step.
 * - A capacitor, a gate or a counter remembers, and a copy of it that runs ahead can part from the circuit's own. So
 *   nothing runs ahead: the interval is taken back to its start and solved again up to the read, in real steps that
 *   begin at each drive change. When the board's step ends the rest of the interval is solved the same way, and that
 *   is the committed circuit, with each drive at the moment the program made it.
 *
 * What it costs:
 * - A read with no change ahead of it costs a comparison, as does one of a pin no change can reach.
 * - Going back takes a copy of the circuit as the step begins. It is kept only for a board whose program can see what
 *   its drives do to wiring that remembers, and for one that has just started, which may be about to. A program that
 *   first touches such wiring later has no start to go back to in that step: its drives wait for the next, which
 *   places them one by one before what the program does then.
 * - The solves are capped at SOLVES_PER_100US, saved up over steps that take fewer, and a board that solves the drives of
 *   those before it again has what they took as well. Past the cap the drives left wait for the next interval, which
 *   replays each of their edges to the chips that count them, and reads take the last levels solved: what every read
 *   would without this.
 * - A chip clocked by a wire with a capacitor has no replay to fall back on, so a board that drives one always keeps
 *   its start, and past the cap each drive that reaches such a wire still gets one solve.
 */
import type { PinEvent } from "./arduino.js";
import type { MicrocontrollerCore, PinDriveState, StepPinSync } from "./mcu.js";

/**
 * Synchronising solves one board may ask for in 100 us, besides those for the drives of the boards before it. What it
 * leaves is saved, up to SAVED_SOLVES. One the engine has to divide (two transistors switch over in it) counts once.
 */
export const SOLVES_PER_100US = 256;
const SAVED_SOLVES = 4 * SOLVES_PER_100US;
/**
 * Drives made in a step that could not be taken back are placed in the next, no closer together than this unless the
 * program made them so (time for a chain of gates to answer), and in no more of it than CARRIED_FRACTION if that
 * allows. Those past its end go on to the one after, for CARRIED_STEPS at most.
 */
const CARRIED_S = 2e-7;
const CARRIED_FRACTION = 1 / 4;
const CARRIED_STEPS = 64;
/** Lengths an interval's parts add up to are out by rounding. Less than this is none, and no solve converges on it. */
const NO_TIME_S = 1e-15;
/** Changes the program made closer together than this stay as far apart (see placeOf). */
const KEPT_S = 2e-7;
/** The shortest synchronising solve, the hosts' own floor. */
const MIN_SOLVE_S = 1e-8;
/** The solve that finds what wiring with no memory does under the present drives. */
const PROBE_S = 1e-6;
/** The first solve after a level moves on logic: what the next gate's delay is late by, so well under one. */
const LOGIC_SOLVE_S = 1e-9;
/**
 * With no new change, wiring that remembers is still moving after the last one. It is brought up to date again once
 * the time since the last solve reaches this fraction of the time since the change, or of the whole step: fine soon
 * after an edge, coarse once the line has had time to settle.
 */
const REFRESH_FRACTION = 1 / 16;
const REFRESH_STEP_FRACTION = 1 / 32;
/** The longest solve in a stretch with no new change, as a fraction of the time since the last one. */
const COAST_FRACTION = 1 / 3;
/** The last solve of an interval with both a line that drifts and logic in it. */
const LAST_SOLVE_S = 2e-7;
/** An output due within this of an interval's end is an edge on its way through the logic there. */
const SETTLING_S = 2e-6;
/** How long after a program last read wiring it had driven it is taken to be still looking. */
const FOLLOW_S = 0.05;
/** A drive on wiring left alone for this many steps, or this long, may be the start of something: it is followed for as many. */
const QUIET_STEPS = 16;
const QUIET_S = 1e-3;
/** How long a new board's steps can be taken back before its program has read anything it drives. */
const YOUNG_S = 0.1;
/** How far a core's clock may part from the circuit's before it has stopped, not only ended between two instructions. */
const STOPPED_S = 1e-6;
/** How far a net moves before its ADC reading does: one step at 5 V. */
const ADC_STEP_V = 5e-3;

/**
 * The board pins whose nets one part or a chain of parts joins. A drive can only reach a pin in its own island:
 * ground, the board's supply pins and nodes an ideal source holds end one, as no pin moves them. (A load that sags the
 * board's supply moves the input threshold with it.)
 */
export interface PinIsland {
  readonly pins: readonly string[];
  readonly analogPins: readonly string[];
  /** A part in it has an analogue state (a capacitor) or a waveform. */
  readonly drifts: boolean;
  /** Logic is in it: an output moves a propagation delay after its input, in a solve of its own. */
  readonly logic: boolean;
  /**
   * A chip in it counts edges the solver has to find: they are on a wire that drifts, and no replay has them
   * (SimEngine._solvedEdgeNodes). Its drives are placed in the interval whether or not the program looks at it.
   */
  readonly counts: boolean;
}

/** What a board's pins read at one solved point. */
export interface PinReadings {
  readonly digital: ReadonlyArray<readonly [pin: string, level: 0 | 1]>;
  readonly analog: ReadonlyArray<readonly [pin: string, volts: number]>;
  readonly vcc: number;
}

/** Edges of one board that a solve replays to the chips on its pins, and the levels they begin from. */
export interface EdgeWindow {
  readonly events: readonly PinEvent[];
  readonly start: ReadonlyMap<string, 0 | 1 | null>;
}

interface DriveChange {
  readonly board: string;
  readonly pin: string;
  readonly state: PinDriveState;
  readonly previous: PinDriveState;
  /** Seconds from the start of the step. */
  readonly at: number;
  /** When it came into the circuit, which can be later. */
  shownAt?: number;
  /** The edges this change recorded on the board. */
  readonly edges: readonly PinEvent[];
}

/** One engine step, as the boards in it may take it back. They share it, as each runs after the one before. */
export interface StepRecord<Snapshot> {
  readonly h: number;
  /** The circuit as the step began, or null when no board asked for it. */
  readonly before: Snapshot | null;
  /** A chip on a board's wiring latched as the interval was solved, and its outputs are still to follow. */
  latched: boolean;
  /** The most solves a board run so far has taken in it. Those after it solve its drives again among their own. */
  spent: number;
  /** The edges the step before left for this one to replay, by board. */
  readonly owed: Map<string, EdgeWindow>;
  /** What each board's pins drove as the interval was solved, when there is more than one board. */
  readonly drives: Map<string, ReadonlyMap<string, PinDriveState>>;
  /** Drives the boards run so far have placed in the interval, in time order. */
  placed: readonly DriveChange[];
  /**
   * What the wiring they follow is, whether a chip on it counts edges only a solve can find, and the circuit time of
   * the last change before this step in a line that drifts there. `answering`: on wiring no board follows, a line with a
   * capacitor has just been driven, and logic behind it is to answer within the interval.
   */
  followed: Readonly<{ logic: boolean; drifts: boolean; counts: boolean; answering: boolean; lastDrift: number }>;
  /** The edges of this step still to replay, for each board that placed drives. The others' are all still to come. */
  readonly left: Map<string, EdgeWindow>;
}

export const NOTHING_FOLLOWED = { logic: false, drifts: false, counts: false, answering: false, lastDrift: -Infinity };

/** The engine, as the synchroniser uses it. */
export interface PinSyncHost<Snapshot> {
  save(): Snapshot;
  restore(snapshot: Snapshot): void;
  /** The circuit's time. */
  now(): number;
  /** Solves the next `h` seconds; false when it did not converge. */
  solve(h: number): boolean;
  /** Seconds until the next moment a part has scheduled (a gate's output), or null. */
  untilNextEvent(): number | null;
  /** Whether a chip took on a new state in the solve just made. Its outputs move in the solve after. */
  chipsMoved(): boolean;
  /** Takes the state the chips have now as the one the next solve starts from. */
  noteChips(): void;
  /** The drives the solves use in place of the boards' present ones, by board; null to stop. */
  setDrives(drives: ReadonlyMap<string, ReadonlyMap<string, PinDriveState>> | null): void;
  /** The edges the next solve replays, by board. */
  setEdges(windows: ReadonlyMap<string, EdgeWindow>): void;
  /** Levels and volts on these pins at the last solve, or as `snapshot` has them. */
  readPins(digital: readonly string[], analog: readonly string[], snapshot?: Snapshot): PinReadings;
}

/** What is known of one island from step to step. */
interface IslandState {
  readonly island: PinIsland;
  readonly remembers: boolean;
  /** The program has read it after driving it. */
  read: boolean;
  /** An output has been on it. */
  driven: boolean;
  /**
   * It remembers, and either the program can see what it does (it has read it after driving it, or has an input on it
   * now) or a chip in it counts edges only a solve can find.
   */
  active: boolean;
  /** Circuit time of the last change in it. */
  lastChange: number;
  /**
   * Until when the program is expected to look at it: its inputs move as the program runs, and its drives are placed in
   * the interval though nothing in the step reads them.
   */
  followedUntil: number;
  /**
   * Until when a pin that was an input a moment ago keeps it active with nothing reading it. A drive after a rest does
   * not move this on, or a chip the program only writes to, a burst at a time, would be followed for good.
   */
  heldUntil: number;
  /** A drive in it has changed since its inputs were last fed, or an edge is on its way through its logic. */
  dirty: boolean;
  /** A drive in it has changed in this step, and is to be placed in the interval even if nothing reads it. */
  due: boolean;
  /** Its inputs move during the step: they are fed as the program gets there, not as the interval ends. */
  moving: boolean;
  /** A drive in it was left for the next interval, which starts with it: the levels before that are the past's. */
  leftOver: boolean;
  /** The interval took a line in it further in one solve than its curve allows so soon after a change. */
  coarse: boolean;
  /** Each drive pattern solved this step, and what the pins read. */
  readonly answers: Map<string, PinReadings>;
}

const NONE: readonly DriveChange[] = [];

/** What has changed at the moment a stretch of solves begins: anything, logic, a line that drifts. */
interface Moved {
  any: boolean;
  logic: boolean;
  drifts: boolean;
}

const levelOf = (state: PinDriveState): 0 | 1 | null => (state === "out-high" ? 1 : state === "out-low" ? 0 : null);

function levelsOf(drives: ReadonlyMap<string, PinDriveState>): Map<string, 0 | 1 | null> {
  return new Map([...drives].map(([pin, state]) => [pin, levelOf(state)]));
}

export class PinSync<Snapshot> implements StepPinSync {
  private readonly states = new Map<string, IslandState>();
  /** Those whose drives have changed in this step, or that were solved for. */
  private readonly touched: IslandState[] = [];
  private readonly remembering: IslandState[] = [];
  /** One of them has a chip whose edges only a solve can find (PinIsland.counts). */
  private readonly counts: boolean;
  /** Pins another model already keeps up to date within the step (H11's readback shadows). */
  private served: ReadonlySet<string> | null = null;
  private beforeRead: (() => void) | null = null;

  private step: StepRecord<Snapshot> = { h: 0, before: null, latched: false, spent: 0, owed: new Map(), drives: new Map(), placed: [], followed: NOTHING_FOLLOWED, left: new Map() };
  /** Logic had an edge on its way through it as the step began, or as the interval ended. */
  private settling = false;
  /** Circuit time as the step began, and as the board was made. */
  private startedAt = 0;
  private madeAt: number;
  /** The core's clock as the step began. */
  private base = 0;
  /** When the last change was made, on the core's clock, and where it was placed, on the circuit's (placeOf). */
  private lastPlaced = { made: -Infinity, placed: -Infinity };
  /** This step began where the board's last one ended. */
  private inStep = false;

  /** A read may find something out of date. */
  private alert = false;
  /** This step's drive changes: this board's, among those earlier boards have placed. */
  private changes: DriveChange[] = [];
  /** How many of `changes` are in `drives`, which are what the solves use once the interval is taken back. */
  private applied = 0;
  /** Those of them that are not in `drives` yet: on wiring that is not followed, made before startShownAt. */
  private held: DriveChange[] = [];
  private drives = new Map<string, Map<string, PinDriveState>>();
  /** Edges not yet replayed at the moment the interval is solved again to. */
  private owed = new Map<string, { events: PinEvent[]; start: ReadonlyMap<string, 0 | 1 | null> }>();
  /** How many of the board's edges in this step have been seen, and those of them not yet placed with a change. */
  private recorded = 0;
  private unplaced: PinEvent[] = [];
  /** The circuit as the interval was committed, once a solve here has moved the engine off it. */
  private committed: Snapshot | null = null;
  /** How far into the step the interval has been solved again, or null while it stands as committed. */
  private solvedTo: number | null = null;
  /** Circuit time of the last change in a line that drifts and that the program follows. */
  private lastDrift = -Infinity;
  /** The same as the interval began. */
  private driftBefore = -Infinity;
  /**
   * The last step's drives, when they reached wiring the program can see and there was no start to go back to. In the
   * interval solved since they all come at once, which a gate does not pass on to the counter behind it; they are at
   * the head of this step's changes, one by one, and what the program does now comes after them.
   */
  private carried: readonly DriveChange[] = NONE;
  /** Those this step leaves. */
  private next: readonly DriveChange[] = NONE;
  /** Seconds from the start of the next step to the first of them. */
  private nextFrom = 0;
  /** What the board drove before them. */
  private beforeCarried: ReadonlyMap<string, PinDriveState> = new Map();
  private carriedUntil = 0;
  private carriedSteps = 0;
  private solves = 0;
  private cap = SOLVES_PER_100US;
  /** How much of that is for the drives of the boards before it, and is not saved. */
  private lent = 0;
  private failed = false;

  constructor(
    private readonly board: string,
    private readonly mcu: MicrocontrollerCore,
    islands: ReadonlyMap<string, PinIsland>,
    private readonly host: PinSyncHost<Snapshot>,
  ) {
    const byIsland = new Map<PinIsland, IslandState>();
    for (const [pin, island] of islands) {
      let state = byIsland.get(island);
      if (!state) {
        state = {
          island, remembers: island.drifts || island.logic, read: false, driven: false, active: false, lastChange: -Infinity, followedUntil: -Infinity, heldUntil: -Infinity,
          dirty: false, due: false, moving: false, leftOver: false, coarse: false, answers: new Map(),
        };
        byIsland.set(island, state);
        if (state.remembers) this.remembering.push(state);
      }
      this.states.set(pin, state);
    }
    this.counts = this.remembering.some(({ island }) => island.counts);
    this.madeAt = host.now();
  }

  /**
   * Goes on from `last`, which kept the same core in step before an edit of the circuit; a pin's wiring may be new.
   * Drives left for the next step are not among it: the solve that starts the edited circuit has them, and their edges.
   */
  adopt(last: PinSync<Snapshot>): void {
    this.madeAt = last.madeAt;
    this.step = last.step;
    this.startedAt = last.startedAt;
    this.base = last.base;
    this.lastDrift = last.lastDrift;
    this.lastPlaced = last.lastPlaced;
    this.solves = last.solves;
    this.cap = last.cap;
    this.lent = last.lent;
    for (const [pin, state] of this.states) {
      const was = last.states.get(pin);
      if (was === undefined || !state.remembers) continue;
      state.read ||= was.read;
      state.driven ||= was.driven;
      state.active ||= was.active;
      state.leftOver ||= was.leftOver;
      state.lastChange = Math.max(state.lastChange, was.lastChange);
      state.followedUntil = Math.max(state.followedUntil, was.followedUntil);
      state.heldUntil = Math.max(state.heldUntil, was.heldUntil);
    }
  }

  /** The core this keeps in step. */
  keeps(mcu: MicrocontrollerCore): boolean {
    return this.mcu === mcu;
  }

  /** Whether the step about to begin may have to be taken back. */
  wantsStart(): boolean {
    let wanted = this.remembering.length > 0 && this.host.now() - this.madeAt < YOUNG_S;
    for (const state of this.remembering) {
      state.active = this.isWatched(state) || (state.active && this.host.now() < state.heldUntil);
      wanted ||= state.active;
    }
    if (wanted) this.settling = this.isSettling();
    return wanted;
  }

  /** Whether logic behind a line with a capacitor, which the program does not follow, has a drive of the last `h` seconds to answer. */
  isAnswering(h: number): boolean {
    const since = this.host.now() - h * (1 + 1e-3);
    return this.remembering.some(({ active, island, lastChange }) => !active && island.logic && island.drifts && lastChange > since);
  }

  /**
   * The engine has solved an interval of `h` seconds from `before`. Returns what the board is to be fed as it begins to
   * run, in place of the interval's end: an input the program follows that moved in the interval moves for the program
   * when it gets there.
   */
  intervalSolved(before: Snapshot | null, h: number): PinReadings | null {
    const startsAt = this.host.now() - h;
    // Not when the board was off, or the host went back to an earlier state.
    this.inStep = Math.abs(this.startedAt + this.step.h - startsAt) <= 1e-3 * h + 1e-12;
    if (!this.inStep) this.lastPlaced = { made: -Infinity, placed: -Infinity };
    this.startedAt = startsAt;
    for (const state of this.remembering) state.moving = state.coarse = false;
    if (before === null) return null;
    this.settling ||= this.isSettling();
    const seen = this.remembering.filter((state) => state.active);
    if (seen.length === 0) return null;
    // Without a line that drifts, drives left for this interval move the inputs as it begins, not in the course of it.
    const past = new Set(seen.filter(({ leftOver, island }) => leftOver && !island.drifts));
    const pins = seen.flatMap(({ island }) => island.pins.filter((pin) => !this.isDriven(pin)));
    const analogPins = seen.flatMap(({ island }) => island.analogPins);
    const start = this.host.readPins(pins, [...analogPins, ...pins], before);
    const end = this.host.readPins(pins, [...analogPins, ...pins]);
    start.digital.forEach(([pin, level], i) => {
      const state = this.states.get(pin)!;
      if (end.digital[i]![1] !== level && !past.has(state)) state.moving = true;
    });
    start.analog.forEach(([pin, volts], i) => {
      if (Math.abs(end.analog[i]![1] - volts) < ADC_STEP_V) return;
      const state = this.states.get(pin)!;
      state.coarse ||= state.island.drifts && startsAt < state.followedUntil && (startsAt - state.lastChange) * COAST_FRACTION < h;
      if (state.coarse || state.island.analogPins.includes(pin)) state.moving = true;
    });
    const moving = ([pin]: readonly [string, number]) => this.states.get(pin)!.moving;
    const analog = start.analog.filter(([pin]) => this.states.get(pin)!.island.analogPins.includes(pin));
    return { digital: start.digital.filter(moving), analog: analog.filter(moving), vcc: start.vcc };
  }

  /**
   * Readies the synchroniser for the board's part of a step. `beforeRead` runs ahead of every read, for the owner of
   * the `served` pins to bring them up to date.
   */
  begin(step: StepRecord<Snapshot>, served: ReadonlySet<string> | null = null, beforeRead: (() => void) | null = null): void {
    this.step = step;
    this.served = served;
    this.beforeRead = beforeRead;
    const allowance = SOLVES_PER_100US * (step.h / 1e-4);
    const saved = Math.max(0, Math.min(this.cap - this.lent, this.cap - this.solves));
    this.lent = step.spent;
    this.cap = Math.max(allowance, Math.min(saved + allowance, SAVED_SOLVES)) + this.lent;
    this.solves = 0;
    this.failed = false;
    this.placeCarried();
    if (step.placed.length > 0 || this.carried.length > 0) this.changes = [...step.placed, ...this.carried].sort((a, b) => a.at - b.at);
    else if (this.changes.length > 0) this.changes = [];
    this.applied = 0;
    this.recorded = 0;
    this.unplaced = [];
    this.committed = null;
    this.solvedTo = null;
    this.alert = false;
    for (const state of this.touched) {
      state.dirty = false;
      state.answers.clear();
    }
    this.touched.length = 0;
    let drifting = false;
    for (const state of this.remembering) {
      // One solve takes an edge through one gate or into one latch, so an interval that has one on its way is solved again.
      state.dirty = (this.settling || (step.latched && this.startedAt < state.followedUntil)) && step.before !== null && state.active && state.island.logic;
      state.due = state.coarse || state.dirty || (state.active && this.carried.some(({ pin }) => this.states.get(pin) === state));
      if (state.leftOver && state.active && step.before !== null) {
        state.dirty = true;
        state.due ||= state.island.logic || this.startedAt < state.followedUntil;
        drifting ||= state.island.drifts;
      }
      state.leftOver = false;
      this.alert ||= state.moving || state.dirty;
    }
    // A line they charge begins its curve with this interval.
    if (drifting) this.lastDrift = this.startedAt;
  }

  /** Spaces the last step's drives out over the start of this one. */
  private placeCarried(): void {
    const carried = (this.carried = this.step.before === null || !this.inStep ? NONE : this.next);
    this.carriedUntil = 0;
    if (carried.length === 0) {
      this.carriedSteps = 0;
      return;
    }
    const closer = (this.step.h * CARRIED_FRACTION) / Math.max(carried.at(-1)!.at - carried[0]!.at, 1e-12);
    // One that was already placed past the last step's end stays as far from those that fitted into it.
    let [at, last] = [this.nextFrom, carried[0]!.at];
    this.carried = carried.map((change) => {
      const gap = change.at - last;
      last = change.at;
      return { ...change, at: (at += Math.min(gap, Math.max(gap * closer, CARRIED_S))) };
    });
    this.carriedUntil = at + CARRIED_S;
    this.carriedSteps++;
  }

  /**
   * Ends the board's part of the step. The engine is left with the committed circuit: as it was, or with this board's
   * drives in it. True when they are, and `left` in the step's record then has the edges still to replay.
   */
  end(): boolean {
    this.beforeRead = null;
    if (this.solvedTo !== null || this.remembering.some((state) => state.due)) this.finish();
    this.base += this.step.h;
    this.step.spent = Math.max(this.step.spent, this.solves);
    const placed = this.solvedTo !== null;
    this.leave(placed ? this.applied : 0, placed);
    if (placed) this.record();
    else {
      if (this.committed !== null) this.host.restore(this.committed);
      this.feed(this.remembering.filter((state) => state.moving));
    }
    this.host.setDrives(null);
    this.committed = null;
    return placed;
  }

  /** Leaves the board's changes from `from` on to the next step. */
  private leave(from: number, placed: boolean): void {
    this.next = NONE;
    if (from >= this.changes.length) return;
    // The interval as it was committed has the carried ones in it already.
    const own = this.changes.slice(from).filter((change) => change.board === this.board && (placed || !this.carried.includes(change)));
    let seen = false;
    for (const { pin } of own) {
      const state = this.states.get(pin);
      if (state?.remembers) state.leftOver = true;
      seen ||= state?.active ?? false;
    }
    const spare = this.carriedSteps < CARRIED_STEPS;
    const carries = this.step.before === null || (this.failed && spare) || (placed && this.carried.length > 0 && spare && this.solves < this.cap);
    if (!seen || !carries || own.length === 0) return;
    this.next = own;
    this.nextFrom = Math.min(Math.max(0, own[0]!.at - this.step.h), CARRIED_S);
  }

  /** Tells the boards after this one, and the next interval, which drives are in the circuit now and which are not. */
  private record(): void {
    const { step } = this;
    const later = this.changes.slice(this.applied);
    for (const [board, drives] of this.drives) {
      const before = step.left.get(board);
      if (before === undefined && board !== this.board) continue;
      const events = later.filter((change) => change.board === board).flatMap(({ edges }) => edges);
      step.left.set(board, { events: before ? [...events, ...before.events] : events, start: levelsOf(drives) });
    }
    // A board that solves the interval again after this one is to make each no sooner than it came into the circuit.
    step.placed = this.changes.slice(0, this.applied).map((change) => ({ ...change, at: change.shownAt! })).sort((a, b) => a.at - b.at);
    if (this.carried.length > 0) {
      // They are among the placed ones now, for a board that solves the interval again after this one.
      const { start } = step.owed.get(this.board)!;
      step.owed.set(this.board, { events: [], start });
      step.drives.set(this.board, this.beforeCarried);
    }
    step.followed = this.followedNow();
  }

  driveChanged(pin: string, state: PinDriveState, previous: PinDriveState, at: number): void {
    const change = { board: this.board, pin, state, previous, at: this.placeOf(at), edges: this.edgesOf(pin) };
    if (change.at === this.carriedUntil && this.carried.length > 0) this.carriedUntil += CARRIED_S;
    // Earlier boards' drives at a later moment come after it.
    let i = this.changes.length;
    while (i > this.applied && this.changes[i - 1]!.at > change.at) i--;
    if (i === this.changes.length) this.changes.push(change);
    else this.changes.splice(i, 0, change);
    const own = this.states.get(pin);
    if (own === undefined) {
      // No pin moves this net (a rail, say), so a pin that lets go of it is back at the net's level at once.
      if (levelOf(state) === null) for (const [, level] of this.host.readPins([pin], []).digital) this.mcu.setInputBit(pin, level);
      return;
    }
    const now = this.startedAt + change.at;
    own.driven ||= levelOf(state) !== null;
    // One pin can both fill a capacitor and watch it, so an input that is driven now may be let go to be read.
    own.active ||= own.remembers && (this.isWatched(own) || levelOf(previous) === null);
    const quiet = QUIET_STEPS * this.step.h;
    if (levelOf(state) === null || levelOf(previous) === null) own.heldUntil = Math.max(own.heldUntil, now + quiet);
    // A pin that lets go of a line does so to look at it.
    const letsGo = levelOf(state) === null && levelOf(previous) !== null;
    if (letsGo || now - own.lastChange > Math.min(quiet, QUIET_S)) own.followedUntil = Math.max(own.followedUntil, now + quiet);
    own.due ||= own.active && this.step.before !== null && (own.island.logic || now < own.followedUntil);
    if (!own.dirty) this.touched.push(own);
    own.dirty = true;
    own.lastChange = now;
    this.alert = true;
  }

  /**
   * The edges recorded with this pin's change. One write can move several pins: all its edges are recorded before the
   * first of them is reported, and each is to be placed with its own pin, as another's wiring may not be followed.
   */
  private edgesOf(pin: string): PinEvent[] {
    const events = this.mcu.getStepPinEvents();
    for (; this.recorded < events.length; this.recorded++) this.unplaced.push(events[this.recorded]!);
    if (this.unplaced.length === 0) return [];
    const now = events.at(-1)!.cycle;
    const mine = this.unplaced.filter((event) => event.pin === pin || event.cycle !== now);
    this.unplaced = mine.length === this.unplaced.length ? [] : this.unplaced.filter((event) => !mine.includes(event));
    return mine;
  }

  beforePinRead(pins: readonly string[], at: number): void {
    this.beforeRead?.();
    if (!this.alert) return;
    let stale: Set<IslandState> | null = null;
    for (const pin of pins) {
      const state = this.states.get(pin);
      if (state !== undefined && this.isStale(state, at) && !this.isServed(pin) && !this.isDriven(pin)) (stale ??= new Set()).add(state);
    }
    if (stale !== null) this.bringUpToDate(stale, at);
  }

  /** The ADC converts whatever is on the pin, the board's own drive included. */
  beforeAdcSample(pin: string, at: number): void {
    const state = this.states.get(pin);
    if (this.alert && state !== undefined && !this.isServed(pin) && this.isStale(state, at)) this.bringUpToDate([state], at);
  }

  /**
   * The last instruction can end past a step, and the next step begins there; a core that has stopped, or a circuit that
   * went on without it, starts the two clocks together again.
   */
  stepBegins(at: number): void {
    if (!this.inStep || Math.abs(at - this.base) > STOPPED_S) this.base = at;
  }

  /** Seconds into the step at a time on the core's clock. */
  private sinceStart(at: number): number {
    return Math.min(Math.max(at - this.base, 0), this.step.h);
  }

  /**
   * Seconds into the step at which a change made then goes in the interval. A core runs whole instructions, so it can
   * make one up to a cycle before the interval begins. Put at the start, it would leave a pulse of one instruction too
   * short to charge anything, so for edges only a solve can find the changes after it keep their distance.
   */
  private placeOf(at: number): number {
    const placed = Math.max(this.sinceStart(at), this.carriedUntil);
    if (!this.counts) return placed;
    const { made, placed: before } = this.lastPlaced;
    const kept = Math.min(this.step.h, Math.max(placed, before - this.startedAt + Math.min(at - made, KEPT_S)));
    this.lastPlaced = { made: at, placed: this.startedAt + kept };
    return kept;
  }

  private isSettling(): boolean {
    const next = this.host.untilNextEvent();
    return next !== null && next < SETTLING_S;
  }

  private isServed(pin: string): boolean {
    return this.served !== null && this.served.has(pin);
  }

  private isWatched(state: IslandState): boolean {
    return state.island.counts || this.isSeen(state);
  }

  /** The program can see what its drives do there. */
  private isSeen({ read, driven, island: { pins, analogPins } }: IslandState): boolean {
    if (read || !driven) return read;
    return analogPins.some((pin) => !pins.includes(pin)) || pins.some((pin) => !this.isServed(pin) && !this.isDriven(pin));
  }

  private isDriven(pin: string): boolean {
    return levelOf(this.mcu.pinDriveState(pin)) !== null;
  }

  /** A drive has changed since the island's inputs were fed, or they have had time to move. */
  private isStale(state: IslandState, at: number): boolean {
    if (state.dirty) return true;
    if (!state.moving) return false;
    const from = this.solvedTo ?? 0;
    const refresh = Math.min((this.startedAt + from - state.lastChange) * REFRESH_FRACTION, this.step.h * REFRESH_STEP_FRACTION);
    return this.sinceStart(at) - from >= Math.max(MIN_SOLVE_S, refresh);
  }

  private bringUpToDate(stale: Iterable<IslandState>, at: number): void {
    const now = Math.min(Math.max(this.sinceStart(at), this.carriedUntil, this.lastPlaced.placed - this.startedAt), this.step.h);
    let again = false;
    for (const state of stale) {
      if (!state.remembers) {
        this.probe(state);
        continue;
      }
      // A drive already in the circuit was not looked at as one that charges the line.
      if (!state.active && state.island.drifts && this.solvedTo !== null && state.lastChange <= this.startedAt + this.solvedTo) {
        this.lastDrift = Math.max(this.lastDrift, state.lastChange);
      }
      state.read = state.active = true;
      state.followedUntil = Math.max(state.followedUntil, this.startedAt + now + FOLLOW_S);
      again = true;
    }
    if (again && this.step.before !== null && !this.failed && this.solves < this.cap) this.solveTo(now);
  }

  /** Feeds the inputs of an island with no memory what the present drives put on them. */
  private probe(state: IslandState): void {
    const { pins, analogPins } = state.island;
    const pattern = pins.map((pin) => this.mcu.pinDriveState(pin)).join();
    const known = state.answers.get(pattern);
    if (known !== undefined) {
      state.dirty = false;
      this.deliver(state, known);
      return;
    }
    if (this.solves >= this.cap) return;
    const here = this.host.save();
    if (this.solvedTo === null) this.committed ??= here;
    const drives = this.solvedTo === null ? this.committedDrives() : new Map(this.drives);
    this.host.setDrives(drives.set(this.board, this.presentDrives()));
    this.solves++;
    if (this.host.solve(PROBE_S)) {
      const answer = this.host.readPins(pins, analogPins);
      state.answers.set(pattern, answer);
      this.touched.push(state);
      state.dirty = false;
      this.deliver(state, answer);
    }
    this.host.restore(here);
    this.host.setDrives(this.solvedTo === null ? null : this.drives);
  }

  private presentDrives(): Map<string, PinDriveState> {
    return new Map(this.mcu.ioPins.map((pin) => [pin, this.mcu.pinDriveState(pin)]));
  }

  /** What the other boards drive at the end of the interval as it is committed. */
  private committedDrives(): Map<string, Map<string, PinDriveState>> {
    const drives = new Map([...this.step.drives].map(([board, own]) => [board, new Map(own)]));
    for (const { board, pin, state } of this.step.placed) drives.get(board)?.set(pin, state);
    return drives;
  }

  /** Takes the interval back to its start, with the drives and the owed edges it began with. */
  private takeBack(): void {
    this.committed ??= this.host.save();
    const own = this.presentDrives();
    // The carried changes bring their edges themselves.
    const replayed = this.carried.length > 0;
    this.beforeCarried = own;
    for (const { board, pin, previous } of [...this.changes].reverse()) if (board === this.board) own.set(pin, previous);
    this.drives = new Map([...this.step.drives].map(([board, drives]) => [board, new Map(drives)]));
    this.drives.set(this.board, new Map(own));
    this.owed = new Map([...this.drives].map(([board, drives]) => {
      const { events, start } = this.step.owed.get(board) ?? { events: [], start: levelsOf(drives) };
      return [board, { events: replayed && board === this.board ? [] : [...events], start }];
    }));
    this.host.restore(this.step.before!);
    this.host.setDrives(this.drives);
    this.lastDrift = this.driftBefore = Math.max(this.lastDrift, this.step.followed.lastDrift);
    this.solvedTo = 0;
    this.held = [];
  }

  /**
   * Solves the interval again up to `at`, with a solve beginning at each change in wiring the program follows, and feeds
   * the inputs there. Stops short at such a change when the solves have run out. Of the other wiring it shows the
   * circuit what the interval begins with and what it ends with, as one solve a step does.
   */
  private solveTo(at: number): void {
    const moved: Moved = { any: false, logic: false, drifts: false };
    if (this.solvedTo === null) {
      this.takeBack();
      // Edges the step before left owed move the circuit as this one begins.
      for (const state of this.remembering) if (state.active) this.mark(moved, state.island);
    }
    const shown = this.startShownAt();
    // The program has begun to follow some of it since, and is to find its own drive there.
    const followed = this.held.filter(({ pin }) => this.states.get(pin)!.active);
    if (followed.length > 0) {
      this.held = this.held.filter((change) => !followed.includes(change));
      for (const change of followed) this.apply(change, true, moved);
    }
    for (; this.applied < this.changes.length; this.applied++) {
      const change = this.changes[this.applied]!;
      // One made as the step ends, or in an instruction that runs past it, belongs to the next.
      if (change.at > at || change.at >= this.step.h) break;
      const own = change.board === this.board;
      const state = this.states.get(change.pin);
      const active = state?.active ?? false;
      const unfollowed = own && !active && (state?.remembers ?? false);
      const releases = change.at >= shown && this.held.length > 0;
      if (releases && !this.release(moved)) return;
      if (unfollowed && change.at < shown) {
        this.held.push(change);
        continue;
      }
      // The first solve since the start is to show what that wiring begins with, and the next what was held back.
      const begins = unfollowed && (this.solvedTo! < shown || releases);
      const timed = !own || active || begins;
      if (timed && change.at > this.solvedTo! + NO_TIME_S) {
        const spent = this.solves >= this.cap;
        if (spent && !this.counts && !this.step.followed.counts) return;
        // The next solve replays an edge no wire with a capacitor waits for.
        if ((!spent || !own || begins || state!.island.counts) && !this.advance(change.at - this.solvedTo!, moved)) return;
      }
      this.apply(change, timed, moved);
    }
    if (at >= shown && !this.release(moved)) return;
    const to = Math.min(this.step.h, moved.any ? Math.max(at, this.solvedTo! + MIN_SOLVE_S) : at);
    if (to > this.solvedTo! + NO_TIME_S && !this.advance(to - this.solvedTo!, moved)) return;
    // An input that is not followed had the interval's end as the step began, and is not to go back from it.
    const ends = this.solvedTo! >= this.step.h - NO_TIME_S;
    this.feed(this.remembering.filter((state) => state.active && (ends || state.moving || state.dirty)));
  }

  /**
   * Until when the interval shows what it begins with on wiring that is not followed. Only the solve taken back may have
   * shown it that. It has been there since the step before, so a chain of gates has the time to answer it. A line with a
   * capacitor gets longer, as it reaches the gates only once it has charged.
   */
  private startShownAt(): number {
    const longest = this.step.h * CARRIED_FRACTION;
    return this.step.followed.answering ? longest : Math.min(CARRIED_S, longest);
  }

  /** Makes the changes held back until then. The changes on wiring that is followed keep their own moments meanwhile. */
  private release(moved: Moved): boolean {
    if (this.held.length === 0) return true;
    const left = this.startShownAt() - this.solvedTo!;
    if (left > NO_TIME_S && !this.advance(left, moved)) return false;
    for (const change of this.held) this.apply(change, true, moved);
    this.held.length = 0;
    return true;
  }

  private apply(change: DriveChange, timed: boolean, moved: Moved): void {
    this.drives.get(change.board)?.set(change.pin, change.state);
    this.owed.get(change.board)?.events.push(...change.edges);
    change.shownAt = Math.max(change.at, this.solvedTo!);
    moved.any = true;
    const own = change.board === this.board ? this.states.get(change.pin) : null;
    if (own?.remembers && !own.active) {
      // Gates are to answer it, but nothing looks at how a line there charges.
      moved.logic ||= timed && own.island.logic;
      return;
    }
    if (timed) this.mark(moved, own?.island ?? this.step.followed);
    if (moved.drifts) this.lastDrift = this.startedAt + change.shownAt;
  }

  private mark(moved: Moved, { logic, drifts }: { logic: boolean; drifts: boolean }): void {
    moved.any = true;
    moved.logic ||= logic;
    moved.drifts ||= drifts;
  }

  /** What is on the wiring this board and those before it follow. */
  private followedNow(): StepRecord<Snapshot>["followed"] {
    let { logic, drifts, answering } = this.step.followed;
    for (const { active, island, lastChange } of this.remembering) {
      answering ||= !active && island.logic && island.drifts && lastChange >= this.startedAt;
      if (!active) continue;
      logic ||= island.logic;
      drifts ||= island.drifts;
    }
    return { logic, drifts, counts: this.counts || this.step.followed.counts, answering, lastDrift: this.driftBefore };
  }

  /** Solves what is left of the interval. Changes past the cap are left to the next. */
  private finish(): void {
    if (this.failed) return;
    this.solveTo(this.step.h);
    const moved: Moved = { any: true, logic: false, drifts: false };
    // Out of solves, it can have stopped before it made those held back.
    if (this.solvedTo === null || !this.release(moved)) return;
    if (this.solvedTo < this.step.h - NO_TIME_S && this.advance(this.step.h - this.solvedTo, moved)) {
      this.feed(this.remembering.filter((state) => state.active));
    }
  }

  /**
   * Solves `span` seconds, which begin with what `moved`, and clears that. Logic takes a first solve of LOGIC_SOLVE_S,
   * and another as each scheduled output moves, so an edge crosses a chain of gates one propagation delay at a time; a
   * line that drifts takes growing ones, so that a charge follows its curve. False when a solve does not converge: the
   * interval stands as it was committed, and the next takes this one's drives.
   */
  private advance(span: number, moved: Moved): boolean {
    const followed = this.followedNow();
    const { drifts: coasts, answering } = followed;
    const events = followed.logic || answering;
    // A line crosses a threshold in the course of a solve, and the gate's delay is only known to start as the solve ends.
    const crosses = (coasts && followed.logic) || answering;
    const { logic } = moved;
    // A line that is not followed can also be on its way as the interval begins.
    const drifts = moved.drifts || (this.step.followed.answering && this.solvedTo! < this.startShownAt());
    this.host.setEdges(this.owed);
    const room = this.step.h - this.solvedTo!;
    let total = span;
    let left = span;
    let late = false;
    let coasted = this.startedAt + this.solvedTo! - this.lastDrift;
    // A chip that only counts needs where the line gets to by the next change. A program may look at any point of it.
    const [first, growth] = this.remembering.some((state) => state.active && this.isSeen(state)) ? [1 / 15, 1.5] : [1 / 7, 3];
    let fine = drifts ? span * first : Infinity;
    let h = logic ? LOGIC_SOLVE_S : Math.min(fine, span);
    let afterChange = moved.any;
    if (events) this.host.noteChips();
    while (left > 0) {
      let step = Math.min(h, left);
      if (coasts && !drifts) step = Math.min(step, Math.max(coasted * COAST_FRACTION, MIN_SOLVE_S));
      if (this.solves >= this.cap || left - step < LOGIC_SOLVE_S) step = left;
      // Room for a gate to answer a line that crosses its threshold before the interval ends.
      if (crosses && step === left && total >= room && step > 2 * LAST_SOLVE_S) step -= LAST_SOLVE_S;
      const event = events ? this.host.untilNextEvent() : null;
      const lands = event !== null && event <= Math.min(step + LOGIC_SOLVE_S, left) && this.solves < this.cap;
      if (lands) step = Math.max(event, 1e-12);
      this.solves++;
      if (!this.host.solve(step)) {
        this.giveUp();
        return false;
      }
      left -= step;
      coasted += step;
      // A chip clocked in this solve moves its outputs in the next, and the delay of a gate behind it starts there.
      const publishes = events && this.host.chipsMoved();
      afterChange = lands || publishes;
      if (left <= 0 && followed.logic && (coasts || publishes) && this.solves < this.cap) {
        // A line that crossed a threshold in this solve did so before its end, and the logic has answered by now.
        const due = publishes ? 0 : this.host.untilNextEvent();
        late = due !== null && due < SETTLING_S && total + due + LOGIC_SOLVE_S < room && (late || publishes || (event === null && step > due));
        if (late) total += left = due! + LOGIC_SOLVE_S;
      }
      h = afterChange ? LOGIC_SOLVE_S : Math.min(fine, left);
      if (!afterChange) fine *= growth;
    }
    this.solvedTo = this.solvedTo! + total;
    moved.any = moved.logic = moved.drifts = false;
    this.owed = new Map([...this.drives].map(([board, drives]) => [board, { events: [], start: levelsOf(drives) }]));
    return true;
  }

  private giveUp(): void {
    this.host.restore(this.committed!);
    this.host.setDrives(null);
    this.solvedTo = null;
    this.failed = true;
  }

  private feed(states: readonly IslandState[]): void {
    const solved = states.map((state) => {
      // From here on the island's inputs are at the moment the interval is solved to.
      if (this.solvedTo !== null) state.moving ||= state.dirty;
      state.dirty = false;
      return this.host.readPins(state.island.pins, state.island.analogPins);
    });
    states.forEach((state, i) => this.deliver(state, solved[i]!));
  }

  /**
   * A level can make the board drive a pin at once (a Pico PWM slice that counts it), on this island or another. That
   * drive is still to be solved, so the islands to be fed are marked up to date before any of them is, not after.
   */
  private deliver(state: IslandState, answer: PinReadings): void {
    for (const [pin, level] of answer.digital) {
      if (this.isServed(pin) || this.isDriven(pin)) continue;
      this.mcu.setInputBit(pin, level);
    }
    for (const [pin, volts] of answer.analog) if (!this.isServed(pin)) this.mcu.setAnalogVolts(pin, volts, answer.vcc);
  }
}
