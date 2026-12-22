/**
 * Keeps what a program reads in step with what it has just driven.
 *
 * The engine solves an interval, feeds each board the levels at its end, then runs the board's program over it. A
 * drive change inside that run reaches the circuit at the next solve, so a pin read a few instructions later would
 * see the circuit as it was before the change: a button matrix scanned with no wait names the wrong button. Here the
 * board's program stops at such a read, the engine's own solver carries the circuit from the change to that cycle,
 * and the read returns the result: pull-ups, diodes, gates and the charge on the line included. When the board's step
 * ends, the circuit goes back to the state its last interval committed, and the next interval solves the final drives
 * as it always has. Nothing solved here is ever published.
 *
 * That next interval starts the drives at its own beginning, not at the cycles they changed. So where the wiring
 * remembers (a charging line, a chain of gates), the look-ahead goes on from step to step beside the committed circuit
 * and feeds the pins it reaches, until the two agree. A pin then sees one edge for one edge of the circuit. A program
 * that has not lately read such wiring soon after driving it gets no look-ahead, only a copy of the circuit kept from its
 * last drives in case it does.
 *
 * What it costs:
 * - A read with no change ahead of it costs a comparison, as does one of a pin no change can reach (see PinIsland).
 * - Where nothing on the wiring remembers (contacts, resistors, diodes), one drive pattern has one answer for the
 *   whole step, so it is solved once however often the program returns to it.
 * - Elsewhere the solves are capped at SOLVES_PER_100US, saved up over steps shorter than that. Past the cap a read
 *   takes the last answer solved for the same drives, changes no read has reached run together, and a pattern not
 *   solved yet still gets a solve, up to twice the cap. A clocked chip misses edges that run together, so the pins it
 *   feeds go back to the committed circuit, which replays every edge, as the step ends.
 */
import type { MicrocontrollerCore, PinDriveState, StepPinSync } from "./mcu.js";

/** Synchronising solves one board may ask for in 100 us before it reuses answers; what it leaves is saved, up to twice this. */
export const SOLVES_PER_100US = 64;
/** The shortest synchronising solve, the hosts' own floor. */
const MIN_SOLVE_S = 1e-8;
/** The first solve after a level moves on logic: what the next gate's delay is late by, so well under one. */
const LOGIC_SOLVE_S = 1e-9;
/**
 * With no new change, wiring that remembers is still moving after the last one. It is brought up to date again once
 * the time since the last solve reaches this fraction of the time since the change: fine soon after an edge, coarse
 * once the line has had time to settle, and about 60 solves from 1 us to 1 ms.
 */
const REFRESH_FRACTION = 1 / 8;
/** The longest solve in a stretch with no new change, as a fraction of the time since the last one. */
const COAST_FRACTION = 1 / 3;
/**
 * Steps with no new drive after which wiring counts as settled, even where the committed circuit has not met the
 * look-ahead (an oscillator's).
 */
const QUIET_STEPS = 16;
/** How long after a program last read wiring it had driven its look-aheads there go on starting without a read. */
const FOLLOW_S = 0.05;
/** How far a core's clock may fall behind the circuit's before it is asleep, not between two instructions. */
const ASLEEP_S = 1e-6;

/**
 * The board pins whose nets one part or a chain of parts joins. A drive can only reach a pin in its own island:
 * ground, the board's supply pins and nodes an ideal source holds end one, as no pin moves them. (A load that sags the
 * board's supply moves the input threshold with it.)
 */
export interface PinIsland {
  readonly pins: readonly string[];
  readonly analogPins: readonly string[];
  readonly nets: readonly string[];
  /** A part in it has state (a capacitor, a clocked chip) or a waveform, so its answer depends on more than the drives. */
  readonly remembers: boolean;
  /** Logic is in it: an output moves a propagation delay after its input, in a solve of its own. */
  readonly logic: boolean;
}

/** What a board's pins read at one solved point. */
export interface PinReadings {
  readonly digital: ReadonlyArray<readonly [pin: string, level: 0 | 1]>;
  readonly analog: ReadonlyArray<readonly [pin: string, volts: number]>;
  readonly vcc: number;
}

/** The engine, as the synchroniser uses it. */
export interface PinSyncHost<Snapshot> {
  save(): Snapshot;
  restore(snapshot: Snapshot): void;
  /** Goes on from a look-ahead an earlier step saved; `committed` is the circuit now, whose failed parts stay failed. */
  resume(ahead: Snapshot, committed: Snapshot): void;
  /** Whether two states hold the same volts on `nets`. */
  agree(a: Snapshot, b: Snapshot, nets: readonly string[]): boolean;
  /** The circuit's time. */
  now(): number;
  /** Solves the next `h` seconds; false when it did not converge. */
  solve(h: number, afterChange: boolean): boolean;
  /** Seconds until the next moment a part has scheduled (a gate's output), or null. */
  untilNextEvent(): number | null;
  /** The drives the solves use for this board instead of the pins' present ones; null to stop. */
  setDrives(drives: ReadonlyMap<string, PinDriveState> | null): void;
  /** Levels and volts on these pins at the last solve. */
  readPins(digital: readonly string[], analog: readonly string[]): PinReadings;
}

interface DriveChange {
  readonly pin: string;
  readonly state: PinDriveState;
  readonly previous: PinDriveState;
  readonly at: number;
}

/** One island with a drive change in the board step under way, or in an earlier one it is still settling from. */
interface IslandStep {
  readonly island: PinIsland;
  /** A drive in it changed since its inputs were last fed. */
  dirty: boolean;
  lastChange: number;
  /** The ADC has sampled a pin in it. */
  sampled: boolean;
  /** Board steps ended since the last change, and how many of the latest found the committed circuit in agreement. */
  quietSteps: number;
  agreedSteps: number;
  /** Each drive pattern solved this step, and what the pins read. */
  readonly answers: Map<string, PinReadings>;
}

export class PinSync<Snapshot> implements StepPinSync {
  private islands: ReadonlyMap<string, PinIsland> = new Map();
  /** Pins another model already keeps up to date within the step (H11's readback shadows). */
  private served: ReadonlySet<string> | null = null;
  private beforeRead: (() => void) | null = null;
  private h = 0;
  /** Solves this step may take before it reuses answers, and before it takes no more at all. */
  private solveCap = SOLVES_PER_100US;
  private hardCap = 0;

  private readonly touched = new Map<PinIsland, IslandStep>();
  private changes: DriveChange[] = [];
  /** Changes already in the drives the last solve used. */
  private applied = 0;
  /** The drives of the look-ahead, null when there is none. */
  private drives: Map<string, PinDriveState> | null = null;
  /** The committed circuit, while the engine holds the look-ahead. */
  private committed: Snapshot | null = null;
  /** Between board steps: the look-ahead, or the circuit `changes` begin from while no read has asked for one. */
  private carried: Snapshot | null = null;
  /** `carried` has been solved ahead, and feeds the pins in `held`. */
  private ahead = false;
  /** Board steps ended since `carried` was kept, and the changes made before the step under way. */
  private keptSteps = 0;
  private earlierChanges = 0;
  /** Islands the program reads soon after driving them, whose look-ahead starts without a read, and its last read. */
  private readonly followed = new Map<PinIsland, number>();
  /** Input pins the carried look-ahead feeds, in place of the engine's sample at the start of a step. */
  private readonly held = new Set<string>();
  /** Circuit time at the end of the last board step. */
  private endedAt = 0;
  /** The board time the look-ahead is solved to. */
  private solvedTo = 0;
  /** When a drive whose timing can be read last changed in the look-ahead. */
  private lastTimed = -Infinity;
  private solves = 0;
  /** Solves past the cap for drives on wiring with no memory, which has no earlier answer to reuse. */
  private latePatterns = 0;
  private failed = false;
  /** The board ran to the end of its step, and the look-ahead was solved to there. */
  private ran = false;
  private finished = false;
  /** Logic whose edges the look-ahead ran together in the step under way. */
  private readonly missedEdges = new Set<PinIsland>();
  /**
   * Logic whose state in the look-ahead is not the circuit's: it missed edges there, or never met the committed one.
   * The look-ahead goes on for the other islands; a read of one of these starts a new one.
   */
  private readonly strayed = new Set<PinIsland>();
  /** The core's clock at the end of its last step, and how far it is behind the circuit's since the look-ahead began. */
  private ranTo = 0;
  private behind = 0;
  /** The level each input was last fed, so an unchanged one is not fed again (a repeat is an edge to the RP2040). */
  private readonly fed = new Map<string, 0 | 1>();

  constructor(
    private readonly mcu: MicrocontrollerCore,
    private readonly host: PinSyncHost<Snapshot>,
  ) {}

  /**
   * The engine has committed `h` more seconds and is about to sample the board's inputs. A look-ahead that did not end
   * where those began (the board was off, or the host went back to an earlier state) no longer describes the circuit.
   */
  committedInterval(h: number): void {
    if (this.carried !== null && Math.abs(this.host.now() - this.endedAt - h) > 1e-3 * h + 1e-12) this.drop();
  }

  /** Whether the look-ahead has already fed this pin the level it starts the step with. */
  holds(pin: string): boolean {
    return this.held.has(pin);
  }

  /**
   * Readies the synchroniser for one board step of `h` seconds. `beforeRead` runs ahead of every read, for the owner
   * of the `served` pins to bring them up to date.
   */
  begin(
    islands: ReadonlyMap<string, PinIsland>,
    h: number,
    served: ReadonlySet<string> | null = null,
    beforeRead: (() => void) | null = null,
  ): void {
    this.islands = islands;
    this.h = h;
    this.served = served;
    this.beforeRead = beforeRead;
    const allowance = SOLVES_PER_100US * (h / 1e-4);
    const saved = Math.max(0, this.solveCap - this.solves);
    this.solveCap = Math.max(allowance, Math.min(saved + allowance, 2 * SOLVES_PER_100US));
    this.hardCap = this.solveCap + Math.max(allowance, 4);
    this.solves = 0;
    this.failed = false;
    this.ran = false;
    this.finished = false;
    this.latePatterns = 0;
    this.earlierChanges = this.changes.length;
  }

  /** Ends the board step: the circuit goes back to the state its last interval committed. */
  end(): void {
    this.beforeRead = null;
    this.endedAt = this.host.now();
    if (!this.ran && this.committed === null) {
      // The board stopped short (a breakpoint), or slept, and the circuit goes on without it.
      this.drop();
      return;
    }
    if (this.committed === null) {
      // A step too short for an instruction leaves the look-ahead where it was.
      if (!this.ahead) this.keepChanges();
      return;
    }
    const committed = this.committed;
    const ahead = this.finished ? this.host.save() : null;
    let due = ahead !== null && this.host.untilNextEvent() !== null;
    this.host.setDrives(null);
    this.host.restore(committed);
    this.committed = null;
    this.endedAt = this.host.now();
    this.held.clear();
    if (ahead !== null) {
      due ||= this.host.untilNextEvent() !== null;
      for (const [island, step] of this.touched) {
        const verdict = this.verdict(step, ahead, committed, due);
        if (verdict !== "follow") {
          if (verdict === "give up" && island.logic) this.strayed.add(island);
          this.touched.delete(island);
          continue;
        }
        step.quietSteps++;
        step.answers.clear();
        for (const pin of [...island.pins, ...island.analogPins]) if (!this.served?.has(pin)) this.held.add(pin);
      }
    }
    this.missedEdges.clear();
    if (this.held.size === 0) {
      this.drop();
      return;
    }
    this.carried = ahead;
    this.ahead = true;
    this.changes = [];
    this.applied = 0;
    for (const pin of this.fed.keys()) if (!this.held.has(pin)) this.fed.delete(pin);
  }

  /** After a step that solved nothing ahead: keeps what a read in the next few would need to start from its drives. */
  private keepChanges(): void {
    for (const [island, step] of this.touched) {
      if (!this.isLive(step) || step.quietSteps++ >= QUIET_STEPS) this.touched.delete(island);
    }
    if (this.touched.size === 0) {
      this.drop();
      return;
    }
    const changedNow = this.changes.length > this.earlierChanges;
    if (this.carried === null || (changedNow && this.keptSteps >= QUIET_STEPS)) {
      this.changes.splice(0, this.earlierChanges);
      this.carried = this.host.save();
      this.solvedTo = this.changes[0]!.at;
      this.keptSteps = 0;
    }
    this.keptSteps++;
  }

  driveChanged(pin: string, state: PinDriveState, previous: PinDriveState, at: number): void {
    const island = this.islands.get(pin);
    if (island === undefined) return;
    this.changes.push({ pin, state, previous, at });
    const step = this.touched.get(island);
    if (step === undefined) {
      this.touched.set(island, { island, dirty: true, lastChange: at, sampled: false, quietSteps: 0, agreedSteps: 0, answers: new Map() });
    } else {
      step.dirty = true;
      step.lastChange = at;
      step.quietSteps = 0;
      step.agreedSteps = 0;
    }
  }

  beforePinRead(pins: readonly string[], at: number): void {
    this.beforeRead?.();
    if (this.touched.size === 0 || this.failed) return;
    let stale: IslandStep[] | null = null;
    for (const step of this.touched.values()) {
      if (!step.dirty && !this.movedOn(step, at)) continue;
      if (pins.some((pin) => this.islands.get(pin) === step.island && this.isOpenInput(pin))) (stale ??= []).push(step);
    }
    if (stale !== null) this.synchronise(stale, at);
  }

  /** The ADC converts whatever is on the pin, the board's own drive included. */
  beforeAdcSample(pin: string, at: number): void {
    if (this.touched.size === 0 || this.failed || this.served?.has(pin)) return;
    const island = this.islands.get(pin);
    const step = island && this.touched.get(island);
    if (!step) return;
    step.sampled = true;
    if (step.dirty || this.movedOn(step, at)) this.synchronise([step], at);
  }

  stepEnds(at: number): void {
    // A core that sleeps with nothing to wake it stops its clock, but the circuit goes on.
    this.behind = Math.max(-ASLEEP_S, this.behind + this.h - (at - this.ranTo));
    this.ranTo = at;
    if (this.touched.size === 0) this.behind = 0;
    if (this.behind > ASLEEP_S) return;
    this.ran = true;
    if (this.touched.size === 0 || this.failed) return;
    if (this.committed === null && this.ahead && at <= this.solvedTo) return;
    for (const [island, readAt] of this.followed) if (at - readAt > FOLLOW_S) this.followed.delete(island);
    const looking = this.committed !== null || this.ahead;
    const live = [...this.touched.values()].some((step) => this.isLive(step) && (looking || this.followed.has(step.island)));
    if (!live) {
      // The program let go of every line the look-ahead was for.
      if (this.committed === null && this.ahead) this.drop();
    } else if (this.solveTo(at)) {
      this.feedAll();
      this.finished = true;
    }
  }

  private drop(): void {
    this.carried = null;
    this.ahead = false;
    this.drives = null;
    this.held.clear();
    this.fed.clear();
    this.touched.clear();
    this.changes = [];
    this.applied = 0;
    this.lastTimed = -Infinity;
    this.behind = 0;
    this.missedEdges.clear();
    this.strayed.clear();
  }

  /** Goes back to the committed circuit and this step's first change. The inputs keep what they were last fed. */
  private restart(): void {
    if (this.committed !== null) {
      this.host.setDrives(null);
      this.host.restore(this.committed);
      this.committed = null;
    }
    this.carried = null;
    this.ahead = false;
    this.applied = 0;
    this.lastTimed = -Infinity;
    this.missedEdges.clear();
    this.strayed.clear();
  }

  /** The wiring remembers, the program can see it and the look-ahead has it right, so it is worth carrying on. */
  private isLive({ island, sampled }: IslandStep): boolean {
    if (!island.remembers || this.strayed.has(island)) return false;
    return sampled || island.analogPins.some((pin) => !island.pins.includes(pin)) || island.pins.some((pin) => this.isOpenInput(pin));
  }

  /**
   * What to do with an island as the step ends, asked of the committed circuit. "settled": the pins read the same from
   * here on, as the two agree; an output that has just switched is not on its net until the next solve, so twice.
   * "give up": the program does not read it, or the two will not meet, so the committed circuit is taken as it is, at a
   * moment when the pins read the same if there is one.
   */
  private verdict(step: IslandStep, ahead: Snapshot, committed: Snapshot, due: boolean): "follow" | "settled" | "give up" {
    if (!this.isLive(step) || this.missedEdges.has(step.island)) return "give up";
    const read = this.followed.has(step.island);
    if (read && step.quietSteps === 0) return "follow";
    const inputs = step.island.pins.filter((pin) => this.isOpenInput(pin));
    if (this.host.readPins(inputs, []).digital.some(([pin, level]) => this.fed.get(pin) !== level)) {
      return step.quietSteps >= 4 * QUIET_STEPS ? "give up" : "follow";
    }
    if (!read || step.quietSteps >= QUIET_STEPS) return "give up";
    const agrees = !(step.island.logic && due) && this.host.agree(ahead, committed, step.island.nets);
    step.agreedSteps = agrees ? step.agreedSteps + 1 : 0;
    return step.agreedSteps === 2 ? "settled" : "follow";
  }

  /** Wiring that remembers has had time to move since it was last solved. */
  private movedOn(step: IslandStep, at: number): boolean {
    if (!step.island.remembers || this.solves >= this.solveCap) return false;
    return at - this.solvedTo >= Math.max(MIN_SOLVE_S, (this.solvedTo - step.lastChange) * REFRESH_FRACTION);
  }

  /** Whether `pin` is an input that is this synchroniser's to feed. */
  private isOpenInput(pin: string): boolean {
    if (this.served?.has(pin)) return false;
    const drive = this.mcu.pinDriveState(pin);
    return drive !== "out-high" && drive !== "out-low";
  }

  private synchronise(stale: IslandStep[], at: number): void {
    for (const { island } of stale) if (island.remembers) this.followed.set(island, at);
    if (stale.some(({ island }) => this.strayed.has(island))) this.restart();
    const keys = stale.map((step) => this.pattern(step.island));
    const spent = this.solves >= this.solveCap;
    const known = stale.map((step, i) => (step.island.remembers && !spent ? undefined : step.answers.get(keys[i]!)));
    if (known.every((answer) => answer !== undefined)) {
      stale.forEach((step, i) => this.feed(step, known[i]!));
      return;
    }
    if (this.solves >= this.hardCap) {
      const fresh = stale.some((step, i) => !step.island.remembers && known[i] === undefined);
      if (!fresh || this.latePatterns >= Math.max(SOLVES_PER_100US, this.solveCap)) return;
      this.latePatterns++;
    }
    if (this.solveTo(at)) this.feedAll();
  }

  private pattern(island: PinIsland): string {
    return island.pins.map((pin) => this.mcu.pinDriveState(pin)).join();
  }

  private feedAll(): void {
    for (const step of this.touched.values()) {
      const answer = this.host.readPins(step.island.pins, step.island.analogPins);
      step.answers.set(this.pattern(step.island), answer);
      this.feed(step, answer);
    }
  }

  private feed(step: IslandStep, answer: PinReadings): void {
    for (const [pin, level] of answer.digital) {
      if (!this.isOpenInput(pin) || this.fed.get(pin) === level) continue;
      this.fed.set(pin, level);
      this.mcu.setInputBit(pin, level);
    }
    for (const [pin, volts] of answer.analog) this.mcu.setAnalogVolts(pin, volts, answer.vcc);
    step.dirty = false;
  }

  /**
   * Carries the look-ahead to board time `at` through every drive change since its last solve. False when a solve does
   * not converge: as when a step fails to, the inputs keep the levels they had and the next interval tries again.
   */
  private solveTo(at: number): boolean {
    // Before a first change with a time of its own, nothing has moved.
    let changed = this.start(at);
    const drives = this.drives!;
    // A change is worth a solve of its own only where its timing can be read later: wiring that remembers, with a
    // reader on it.
    const timed = new Set<string>();
    const edges = new Map<string, PinIsland>();
    let logic = false;
    for (const step of this.touched.values()) {
      if (!this.isLive(step)) continue;
      logic ||= step.island.logic;
      for (const pin of step.island.pins) {
        timed.add(pin);
        if (step.island.logic) edges.set(pin, step.island);
      }
    }
    while (this.applied < this.changes.length) {
      const change = this.changes[this.applied]!;
      if (change.at > this.solvedTo && timed.has(change.pin)) {
        // Past the cap no change gets its own solve, and the last drives stand for the whole stretch.
        if (this.solves < (edges.has(change.pin) ? this.hardCap : this.solveCap)) {
          // A burst nobody read inside takes one solve for each change, so that the cap reaches further into it.
          const burst = (this.changes.length - this.applied) * 8 > this.solveCap - this.solves;
          const coast = burst ? Infinity : this.solvedTo - this.lastTimed;
          if (!this.advance(change.at - this.solvedTo, changed && !burst, changed, logic && !burst, coast)) return this.fail();
          this.solvedTo = change.at;
          changed = false;
        } else if (edges.has(change.pin)) this.missedEdges.add(edges.get(change.pin)!);
      }
      drives.set(change.pin, change.state);
      changed = true;
      if (timed.has(change.pin)) this.lastTimed = change.at;
      this.applied++;
    }
    const left = Math.max(at - this.solvedTo, MIN_SOLVE_S);
    if (!this.advance(left, changed && timed.size > 0, changed, logic, this.solvedTo - this.lastTimed)) return this.fail();
    this.solvedTo = Math.max(at, this.solvedTo);
    return true;
  }

  private fail(): false {
    this.failed = true;
    return false;
  }

  /**
   * Puts the look-ahead in the engine, on the step's first solve: the one an earlier step carried here, or a new one
   * from the circuit and drives as they were before the changes. True when it is new.
   */
  private start(at: number): boolean {
    if (this.committed !== null) return false;
    this.committed = this.host.save();
    const states = new Map(this.mcu.ioPins.map((pin) => [pin, this.mcu.pinDriveState(pin)]));
    let i = this.changes.length - 1;
    for (; i >= this.earlierChanges; i--) states.set(this.changes[i]!.pin, this.changes[i]!.previous);
    // The engine sampled the pins that were inputs as this step began.
    const sampled = [...states].filter(([pin, state]) => state !== "out-high" && state !== "out-low" && !this.fed.has(pin));
    for (const [pin, level] of this.host.readPins(sampled.map(([pin]) => pin), []).digital) this.fed.set(pin, level);
    if (this.carried !== null) this.host.resume(this.carried, this.committed);
    else this.solvedTo = this.changes[0]?.at ?? at;
    for (; i >= 0; i--) states.set(this.changes[i]!.pin, this.changes[i]!.previous);
    this.drives = states;
    this.host.setDrives(states);
    return !this.ahead;
  }

  /**
   * Solves `span` seconds. Straight after a change, wiring that remembers takes them in growing steps (`fine`), so a
   * charging line follows its curve. Logic starts at LOGIC_SOLVE_S, and starts there again as each scheduled output
   * moves, so an edge crosses a chain of gates one propagation delay at a time.
   */
  private advance(span: number, fine: boolean, changed: boolean, logic: boolean, sinceChange: number): boolean {
    let left = span;
    let coasted = fine || logic ? Infinity : sinceChange;
    let h = !fine ? span : logic ? LOGIC_SOLVE_S : span / 15;
    const growth = logic ? 4 : 2;
    let afterChange = changed;
    while (left > 0) {
      let step = Math.min(h, left, Math.max(coasted * COAST_FRACTION, MIN_SOLVE_S));
      if (this.solves >= this.hardCap || left - step < MIN_SOLVE_S) step = left;
      const event = logic ? this.host.untilNextEvent() : null;
      const lands = event !== null && event <= Math.min(step + LOGIC_SOLVE_S, left);
      if (lands && this.solves < this.hardCap) step = Math.max(event, 1e-12);
      if (!this.host.solve(step, afterChange)) return false;
      this.solves++;
      left -= step;
      coasted += step;
      afterChange = lands;
      h = lands ? LOGIC_SOLVE_S : h * growth;
    }
    return true;
  }
}
