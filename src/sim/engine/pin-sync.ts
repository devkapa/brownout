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
 * What it costs:
 * - A read with no change ahead of it costs a comparison, as does one of a pin no change can reach (see PinIsland).
 * - Where nothing on the wiring remembers (contacts, resistors, diodes), one drive pattern has one answer for the
 *   whole step, so it is solved once however often the program returns to it.
 * - Elsewhere the solves are capped at SOLVES_PER_100US. Past the cap a read takes the last answer solved for the same
 *   drives, and a pattern not solved yet still gets a solve, up to twice the cap.
 */
import type { MicrocontrollerCore, PinDriveState, StepPinSync } from "./mcu.js";

/** Synchronising solves one board may ask for in 100 us of step before it reuses answers. */
export const SOLVES_PER_100US = 64;
/** The shortest synchronising solve, the hosts' own floor. */
const MIN_SOLVE_S = 1e-8;
/**
 * With no new change, wiring that remembers is still moving after the last one. It is brought up to date again once
 * the time since the last solve reaches this fraction of the time since the change: fine soon after an edge, coarse
 * once the line has had time to settle, and about 60 solves from 1 us to 1 ms.
 */
const REFRESH_FRACTION = 1 / 8;
/**
 * A step commits one level of a chain of gates, so a change made late in one step is still crossing them in the next
 * few. Logic is solved ahead by SETTLE_S on its first read in each of up to SETTLE_STEPS steps after a change, while an
 * output is still due.
 */
const SETTLE_STEPS = 16;
const SETTLE_S = 1e-6;

/**
 * The board pins whose nets one part or a chain of parts joins. A drive can only reach a pin in its own island:
 * ground, the board's supply pins and nodes an ideal source holds end one, as no pin moves them. (A load that sags the
 * board's supply moves the input threshold with it.)
 */
export interface PinIsland {
  readonly pins: readonly string[];
  readonly analogPins: readonly string[];
  /** A part in it has state (a capacitor, a clocked chip), so its answer depends on more than the drives. */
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

/** One island's part in the board step under way. */
interface IslandStep {
  readonly island: PinIsland;
  /** A drive in it changed since its inputs were last fed. */
  dirty: boolean;
  lastChange: number;
  /** Each drive pattern solved this step, and what the pins read. */
  readonly answers: Map<string, PinReadings>;
}

export class PinSync<Snapshot> implements StepPinSync {
  private mcu!: MicrocontrollerCore;
  private islands: ReadonlyMap<string, PinIsland> = new Map();
  /** Pins another model already keeps up to date within the step (H11's readback shadows). */
  private served: ReadonlySet<string> | null = null;
  private beforeRead: (() => void) | null = null;
  private solveCap = 0;

  private readonly touched = new Map<PinIsland, IslandStep>();
  private changes: DriveChange[] = [];
  /** Changes already in the drives the last solve used. */
  private applied = 0;
  private drives: Map<string, PinDriveState> | null = null;
  /** Islands of logic a recent step's change may still be crossing, and for how many more steps. */
  private readonly settling = new Map<PinIsland, number>();
  private snapshot: Snapshot | null = null;
  /** The board time the circuit is solved to. */
  private solvedTo = 0;
  private solves = 0;
  private failed = false;
  /** The level each input was last fed, so an unchanged one is not fed again (a repeat is an edge to the RP2040). */
  private readonly fed = new Map<string, 0 | 1>();

  constructor(private readonly host: PinSyncHost<Snapshot>) {}

  /**
   * Readies the synchroniser for one board step of `h` seconds. `beforeRead` runs ahead of every read, for the owner
   * of the `served` pins to bring them up to date.
   */
  begin(
    mcu: MicrocontrollerCore,
    islands: ReadonlyMap<string, PinIsland>,
    h: number,
    served: ReadonlySet<string> | null = null,
    beforeRead: (() => void) | null = null,
  ): void {
    this.mcu = mcu;
    this.islands = islands;
    this.served = served;
    this.beforeRead = beforeRead;
    this.solveCap = SOLVES_PER_100US * Math.max(1, h / 1e-4);
    for (const [island, left] of this.settling) {
      if (islands.get(island.pins[0]!) !== island) continue;
      if (left === 0 || (left < SETTLE_STEPS && this.host.untilNextEvent() === null)) {
        this.settling.delete(island);
        continue;
      }
      this.settling.set(island, left - 1);
      this.touched.set(island, { island, dirty: true, lastChange: -Infinity, answers: new Map() });
    }
  }

  /** Ends the board step: the circuit goes back to the state its last interval committed. */
  end(): void {
    if (this.snapshot !== null) {
      this.host.setDrives(null);
      this.host.restore(this.snapshot);
      this.snapshot = null;
      this.drives = null;
      this.fed.clear();
    }
    if (this.touched.size > 0) {
      for (const { island, lastChange } of this.touched.values()) {
        if (island.logic && lastChange > -Infinity) this.settling.set(island, SETTLE_STEPS);
      }
      this.changes = [];
      this.touched.clear();
    }
    this.applied = 0;
    this.solves = 0;
    this.failed = false;
    this.beforeRead = null;
    this.served = null;
  }

  driveChanged(pin: string, state: PinDriveState, previous: PinDriveState, at: number): void {
    const island = this.islands.get(pin);
    if (island === undefined) return;
    this.changes.push({ pin, state, previous, at });
    const step = this.touched.get(island);
    if (step === undefined) this.touched.set(island, { island, dirty: true, lastChange: at, answers: new Map() });
    else {
      step.dirty = true;
      step.lastChange = at;
    }
  }

  beforePinRead(pins: readonly string[], at: number): void {
    this.beforeRead?.();
    if (this.touched.size === 0 || this.failed) return;
    let stale: IslandStep[] | null = null;
    for (const step of this.touched.values()) {
      if (!step.dirty && !this.movedOn(step, at)) continue;
      if (this.reads(step.island, pins)) (stale ??= []).push(step);
    }
    if (stale !== null) this.synchronise(stale, at);
  }

  /** Wiring that remembers has had time to move since it was last solved. */
  private movedOn(step: IslandStep, at: number): boolean {
    if (!step.island.remembers || this.solves >= this.solveCap) return false;
    return at - this.solvedTo >= Math.max(MIN_SOLVE_S, (this.solvedTo - step.lastChange) * REFRESH_FRACTION);
  }

  /** Whether one of `pins` is an input in `island` that is this synchroniser's to feed. */
  private reads(island: PinIsland, pins: readonly string[]): boolean {
    return pins.some((pin) => this.islands.get(pin) === island && this.isOpenInput(pin));
  }

  private isOpenInput(pin: string): boolean {
    if (this.served?.has(pin)) return false;
    const drive = this.mcu.pinDriveState(pin);
    return drive !== "out-high" && drive !== "out-low";
  }

  private synchronise(stale: IslandStep[], at: number): void {
    const keys = stale.map((step) => this.pattern(step.island));
    const spent = this.solves >= this.solveCap;
    const known = stale.map((step, i) => (step.island.remembers && !spent ? undefined : step.answers.get(keys[i]!)));
    if (known.every((answer) => answer !== undefined)) {
      stale.forEach((step, i) => this.feed(step, known[i]!));
      return;
    }
    if (this.solves >= 2 * this.solveCap) return;
    if (!this.solveTo(at)) {
      // As when a step fails to converge: the inputs keep the levels they had, and the next interval tries again.
      this.failed = true;
      return;
    }
    for (const step of this.touched.values()) {
      const answer = this.host.readPins(step.island.pins, step.island.analogPins);
      step.answers.set(this.pattern(step.island), answer);
      this.feed(step, answer);
    }
  }

  private pattern(island: PinIsland): string {
    return island.pins.map((pin) => this.mcu.pinDriveState(pin)).join();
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

  /** Carries the circuit to board time `at` through every drive change since the last solve. */
  private solveTo(at: number): boolean {
    const drives = this.start(at);
    // A change is worth a solve of its own only where its timing can be read later: wiring that remembers, with an
    // input on it. Past the cap no change is, and the last drives stand for the whole stretch.
    const timed = new Set<string>();
    if (this.solves < this.solveCap) {
      for (const { island } of this.touched.values()) {
        if (island.remembers && island.pins.concat(island.analogPins).some((pin) => this.isOpenInput(pin))) {
          for (const pin of island.pins) timed.add(pin);
        }
      }
    }
    const logic = [...this.touched.keys()].some((island) => island.logic && timed.has(island.pins[0]!));
    let changed = this.solves === 0;
    while (this.applied < this.changes.length) {
      const change = this.changes[this.applied]!;
      if (change.at > this.solvedTo && timed.has(change.pin)) {
        if (!this.advance(change.at - this.solvedTo, changed, timed.size > 0, logic)) return false;
        this.solvedTo = change.at;
        changed = false;
      }
      drives.set(change.pin, change.state);
      changed = true;
      this.applied++;
    }
    const left = Math.max(at - this.solvedTo, MIN_SOLVE_S);
    if (!this.advance(left, changed, timed.size > 0, logic)) return false;
    this.solvedTo = Math.max(at, this.solvedTo);
    return true;
  }

  /** On the step's first solve: keeps the committed circuit, and works back to the drives it was solved with. */
  private start(at: number): Map<string, PinDriveState> {
    if (this.drives !== null) return this.drives;
    this.snapshot = this.host.save();
    const drives = new Map<string, PinDriveState>();
    for (const pin of this.mcu.ioPins) drives.set(pin, this.mcu.pinDriveState(pin));
    for (let i = this.changes.length - 1; i >= 0; i--) drives.set(this.changes[i]!.pin, this.changes[i]!.previous);
    const inputs = [...drives].filter(([, state]) => state !== "out-high" && state !== "out-low").map(([pin]) => pin);
    for (const [pin, level] of this.host.readPins(inputs, []).digital) this.fed.set(pin, level);
    this.solvedTo = this.changes[0]?.at ?? at - SETTLE_S;
    this.drives = drives;
    this.host.setDrives(drives);
    return drives;
  }

  /**
   * Solves `span` seconds. Straight after a change, wiring that remembers takes them in growing steps, so a charging
   * line follows its curve; logic starts at the floor, and starts there again as each scheduled output moves, so an
   * edge crosses a chain of gates one propagation delay at a time.
   */
  private advance(span: number, changed: boolean, remembers: boolean, logic: boolean): boolean {
    let left = span;
    let h = !remembers || !changed ? span : logic ? MIN_SOLVE_S : span / 15;
    const growth = logic ? 4 : 2;
    let afterChange = changed;
    while (left > 0) {
      let step = Math.min(h, left);
      if (this.solves >= 2 * this.solveCap || left - step < MIN_SOLVE_S) step = left;
      const event = logic ? this.host.untilNextEvent() : null;
      const lands = event !== null && event < step;
      if (lands && this.solves < 2 * this.solveCap) step = Math.max(event, 1e-12);
      if (!this.host.solve(step, afterChange)) return false;
      this.solves++;
      left -= step;
      afterChange = lands;
      h = lands ? MIN_SOLVE_S : h * growth;
    }
    return true;
  }
}
