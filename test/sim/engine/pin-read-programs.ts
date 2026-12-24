/**
 * Random programs that drive and read pins on several groups of wiring at once, run on a scripted board, and the
 * reference they are held to: the same program with an engine step ending at every drive and every read, which needs
 * nothing but the solver to be right.
 */
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import type { MicrocontrollerCore, PinDriveState, PinEvent, StepPinSync } from "../../../src/sim/engine/mcu.js";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

/** What a group of wiring is, for the count of wrong reads. */
export type WiringKind = "rc" | "gate" | "counter" | "contacts";

export type Op =
  /**
   * `line`: a pin on the slow line this one drives, or follows, ahead of a gate or a comparator that `trips` at these
   * volts. The line's say how sure the answer is.
   */
  | { t: number; do: "drive"; pin: string; state: PinDriveState; line?: string; trips?: readonly number[]; clocks?: Counter; group?: Group }
  /** `loose`: a read whose answer depends on where in its chatter a loop is caught. */
  | { t: number; do: "read" | "adc"; pin: string; kind: WiringKind; line?: string; trips?: readonly number[]; loose?: boolean; group?: Group };

/** A 74LS161 on a wire with a capacitor, which the drives that name it clock. */
interface Counter {
  readonly id: string;
}

interface BoardProgram {
  readonly board: string;
  readonly ops: readonly Op[];
  /** Inputs whose level is never in doubt: not on a slow line, nor a gate's answer to one. */
  readonly sure: ReadonlySet<string>;
}

/** What each board runs, on one circuit. */
export interface PinProgram {
  readonly circuit: SimCircuit;
  readonly boards: readonly BoardProgram[];
  readonly counters: readonly Counter[];
  readonly durationS: number;
}

/** One read: a level or volts. */
interface Read {
  readonly kind: WiringKind;
  readonly analog: boolean;
  readonly value: number;
}

const CLOCK_HZ = 16e6;
const CYCLE_S = 1 / CLOCK_HZ;
/** The Uno's input threshold in the engine, at 5 V. */
const THRESHOLD_V = 3;
/**
 * Reads of a line this close to a threshold, and ADC readings this close to each other, are not told apart: what the
 * solver's own steps, a third of the time since the change, leave between the two on a line that charges.
 */
const TOLERANCE_V = 0.4;
/** After this long a board's step can be taken back only once its program has read wiring it drives. */
const LATE_S = 0.1;
/** How many time constants a line takes to forget that it moved late. */
const SETTLED_TAUS = 4;
/** Between these a 74LS161 may take its clock for high or low. */
const CLOCK_V = [0.8, 2];
/** Where a 74HC14's input goes high and low at 5 V. */
const SCHMITT_V = [2.7, 1.6];

/** A circuit the engine cannot solve at all, which says nothing about reads. */
export class Unsolvable extends Error {}

const PORTS = [
  ["d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"],
  ["d8", "d9", "d10", "d11", "d12", "d13"],
  ["a0", "a1", "a2", "a3", "a4", "a5"],
];
const PORT_OF = new Map(PORTS.flatMap((port) => port.map((pin) => [pin, port] as const)));

/** A board that runs a list of drives and reads at set times. */
export class ScriptedMcu implements MicrocontrollerCore {
  readonly ioPins = PORTS.flat();
  readonly analogPins = PORTS[2]!;
  readonly reads: Read[] = [];
  /** Changes of level fed to each pin while it was an input. */
  readonly edges = new Map<string, number>();
  setStepPinSync?: (sync: StepPinSync | null) => void;
  onOp: ((op: Op) => void) | null = null;
  private readonly drives = new Map<string, PinDriveState>();
  private readonly levels = new Map<string, 0 | 1>();
  private readonly volts = new Map<string, number>();
  private events: PinEvent[] = [];
  private sync: StepPinSync | null = null;
  private next = 0;
  private end = 0;
  private ranTo = 0;
  private steps = 0;

  /**
   * `synced`: it stops at its reads, and its last instruction can end past the step, as a real core's does. Without
   * `records` it keeps no edges for the engine to replay to the chips on its pins.
   */
  constructor(private readonly ops: readonly Op[], private readonly synced: boolean, private readonly records = true) {
    if (synced) this.setStepPinSync = (sync) => void (this.sync = sync);
  }

  step(seconds: number): void {
    this.events = [];
    this.sync?.stepBegins(this.ranTo);
    this.end += seconds;
    const clock = this.ranTo = this.end + (this.synced ? (this.steps++ % 3) * CYCLE_S : 1e-10);
    for (let op = this.ops[this.next]; op !== undefined && op.t < clock; op = this.ops[++this.next]) this.run(op);
  }

  /** How long the board has run for. */
  get ranForS(): number {
    return this.end;
  }

  private run(op: Op): void {
    this.onOp?.(op);
    if (op.do === "drive") {
      const previous = this.pinDriveState(op.pin);
      if (previous === op.state) return;
      this.drives.set(op.pin, op.state);
      const [before, level] = [levelOf(previous), levelOf(op.state)];
      if (level !== before && this.records) this.events.push({ pin: op.pin, level, cycle: Math.round(op.t * CLOCK_HZ) });
      this.sync?.driveChanged(op.pin, op.state, previous, op.t);
      return;
    }
    if (op.do === "adc") this.sync?.beforeAdcSample(op.pin, op.t);
    else this.sync?.beforePinRead(PORT_OF.get(op.pin)!, op.t);
    const value = op.do === "adc" ? this.volts.get(op.pin) ?? 0 : levelOf(this.pinDriveState(op.pin)) ?? this.levels.get(op.pin) ?? 0;
    this.reads.push({ kind: op.kind, analog: op.do === "adc", value });
  }

  pinDriveState(pin: string): PinDriveState {
    return this.drives.get(pin) ?? "input";
  }

  setInputBit(pin: string, level: 0 | 1): void {
    if (this.levels.has(pin) && this.levels.get(pin) !== level) this.edges.set(pin, (this.edges.get(pin) ?? 0) + 1);
    this.levels.set(pin, level);
  }

  setAnalogVolts(pin: string, volts: number): void {
    this.volts.set(pin, volts);
  }

  getStepPinEvents(): readonly PinEvent[] {
    return this.events;
  }

  clearStepPinEvents(): void {
    this.events = [];
  }

  reset(): void {}
}

const levelOf = (state: PinDriveState): 0 | 1 | null => (state === "out-high" ? 1 : state === "out-low" ? 0 : null);

/** mulberry32. */
export function randomOf(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 2 ** 32;
  };
}

/** Wiring on some of the board's pins, and one thing a program does with it: adds its steps, and returns when it is done. */
interface Group {
  /** The time constant of the slow line in it. */
  readonly tau?: number;
  act(at: number, reads: boolean): number;
}

/**
 * Programs of about `durationS` for some boards, each on one to five groups of wiring of its own, and with `clocks` on a
 * counter or two clocked by wires with a capacitor.
 */
export function randomProgram(seed: number, durationS: number, boards = 1, clocks = false): PinProgram {
  const random = randomOf(seed);
  const circuit = { components: [] as Component[], wires: [] as Wire[] };
  const programs = Array.from({ length: boards }, (_, i) => boardProgram(random, durationS, circuit, `uno${i + 1}`, clocks));
  for (let i = 2; i <= boards; i++) circuit.wires.push({ from_component: "uno1", from_pin: "gnd", to_component: `uno${i}`, to_pin: "gnd" });
  const end = Math.max(...programs.map(({ ops }) => ops.at(-1)!.t));
  const counters = new Set(programs.flatMap(({ ops }) => ops.flatMap((op) => (op.do === "drive" && op.clocks) || [])));
  return { circuit, boards: programs, counters: [...counters], durationS: end + 1e-3 };
}

function boardProgram(
  random: () => number, durationS: number, { components, wires }: { components: Component[]; wires: Wire[] }, board: string, clocks: boolean,
): BoardProgram {
  const pick = <T>(from: readonly T[]): T => from[Math.floor(random() * from.length)]!;
  const between = (low: number, high: number) => low * (high / low) ** random();
  const cycles = (t: number) => Math.round(t * CLOCK_HZ) * CYCLE_S;

  components.push({ id: board, kind: "arduino_uno", pins: cloneArduinoUnoPins().map((pin) => ({ id: pin.id })), params: { vcc: 5, usb_power: 1 } });
  const ops: Op[] = [];
  const sure = new Set<string>();
  const free = ["d2", "d3", "d4", "d5", "d6", "d7", "d8", "d9", "d10", "d11", "d12", "d13"];
  const freeAnalog = ["a0", "a1", "a2", "a3", "a4", "a5"];
  const pinFrom = (pins: string[]) => pins.splice(Math.floor(random() * pins.length), 1)[0]!;
  const part = (kind: string, pins: string, params: Record<string, number> = {}): string => {
    const id = `p${components.length}`;
    components.push({ id, kind, pins: pins.split(",").map((pin) => ({ id: pin })), params });
    return id;
  };
  const wire = (from: string, fromPin: string, to: string, toPin: string) =>
    void wires.push({ from_component: from, from_pin: fromPin, to_component: to, to_pin: toPin });
  const resistor = (ohms: number) => part("resistor", "a,b", { resistance: ohms });
  const supplied = (kind: string, pins: string): string => {
    const id = part(kind, pins);
    wire(board, "5v", id, "vcc");
    wire(board, "gnd", id, "gnd");
    return id;
  };
  const inverters = () => supplied("74ls04", "1a,1y,2a,2y,3a,3y,gnd,4y,4a,5y,5a,6y,6a,vcc");

  const drive = (t: number, pin: string, state: PinDriveState) => void ops.push({ t: cycles(t), do: "drive", pin, state });
  const read = (t: number, pin: string, kind: WiringKind) =>
    void ops.push({ t: cycles(t), do: pin.startsWith("a") && kind === "rc" && random() < 0.4 ? "adc" : "read", pin, kind });

  /** A resistor from one pin charges a capacitor another reads. */
  function line(): Group {
    const [out, input] = [pinFrom(free), pinFrom(freeAnalog.length > 0 && random() < 0.4 ? freeAnalog : free)];
    const [r, tau] = [resistor(10_000), between(5e-6, 2e-3)];
    const c = part("capacitor", "a,b", { capacitance: tau / 10_000 });
    wire(board, out, r, "a"); wire(r, "b", board, input); wire(c, "a", board, input); wire(c, "b", board, "gnd");
    let high = false;
    return {
      tau,
      act(at, reads) {
        high = !high;
        drive(at, out, high ? "out-high" : "out-low");
        return reads ? poll(at, input, tau) : at;
      },
    };
  }

  /** Looks at a line a few times over two or three time constants after `at`. */
  function poll(at: number, pin: string, tau: number): number {
    const every = pick([tau / 12, tau / 4, 5e-7, 4e-5]);
    let t = at + pick([2.5e-7, tau / 5]);
    for (let n = 3 + Math.floor(random() * 25); n > 0; n--, t += every) read(t, pin, "rc");
    return t;
  }

  /** One pin that empties a capacitor, lets go, and watches a resistor fill it. */
  function sensor(): Group {
    const [pin, tau] = [pinFrom(freeAnalog.length > 0 && random() < 0.4 ? freeAnalog : free), between(2e-5, 2e-3)];
    const r = resistor(47_000);
    const c = part("capacitor", "a,b", { capacitance: tau / 47_000 });
    wire(board, pin, r, "a"); wire(r, "b", board, "5v"); wire(c, "a", board, pin); wire(c, "b", board, "gnd");
    return {
      tau,
      act(at, reads) {
        drive(at, pin, "out-low");
        const letGo = at + pick([5e-6, 1e-4]);
        drive(letGo, pin, "input");
        return reads ? poll(letGo, pin, tau) : letGo;
      },
    };
  }

  /** A chain of inverters. */
  function gates(): Group {
    const [out, input, u, n] = [pinFrom(free), pinFrom(free), inverters(), 1 + Math.floor(random() * 4)];
    wire(board, out, u, "1a");
    for (let i = 1; i < n; i++) wire(u, `${i}y`, u, `${i + 1}a`);
    wire(u, `${n}y`, board, input);
    sure.add(input);
    let high = false;
    return {
      act(at, reads) {
        let t = at;
        for (let k = pick([1, 1, 2, 7, 40]); k > 0; k--) {
          high = !high;
          drive(t, out, high ? "out-high" : "out-low");
          t += pick([2.5e-7, 1e-6, 1e-5]);
          if (reads && random() < 0.5) read(t, input, "gate");
          t += 2.5e-7;
        }
        if (reads) read((t += pick([0, 3e-5, 1.2e-3])), input, "gate");
        return t;
      },
    };
  }

  /** A slow line that a Schmitt gate, or a comparator with half the supply on its other input, squares up. */
  function delay(): Group {
    const [out, input, middle, tau] = [pinFrom(free), pinFrom(free), pinFrom(freeAnalog.length > 0 ? freeAnalog : free), between(5e-6, 2e-3)];
    const r = resistor(10_000);
    const c = part("capacitor", "a,b", { capacitance: tau / 10_000 });
    wire(board, out, r, "a"); wire(r, "b", board, middle); wire(c, "a", board, middle); wire(c, "b", board, "gnd");
    const compares = random() < 0.4;
    if (compares) {
      const [u, upper, lower, pull] = [part("lm393", "1,2,3,4,5,6,7,8"), resistor(10_000), resistor(10_000), resistor(4700)];
      wire(board, "5v", u, "8"); wire(board, "gnd", u, "4");
      wire(board, "5v", upper, "a"); wire(upper, "b", u, "2"); wire(lower, "a", u, "2"); wire(lower, "b", board, "gnd");
      wire(board, middle, u, "3"); wire(u, "1", board, input); wire(pull, "a", board, input); wire(pull, "b", board, "5v");
    } else {
      const u = supplied("74hc14", "1a,1y,2a,2y,3a,3y,gnd,4y,4a,5y,5a,6y,6a,vcc");
      wire(board, middle, u, "1a"); wire(u, "1y", board, input);
    }
    const trips = compares ? [2.5] : SCHMITT_V;
    let high = false;
    return {
      tau,
      act(at, reads) {
        high = !high;
        ops.push({ t: cycles(at), do: "drive", pin: out, state: high ? "out-high" : "out-low", line: middle, trips });
        if (!reads) return at;
        const every = pick([tau / 12, tau / 4, 5e-7]);
        let t = at + pick([2.5e-7, tau / 5]);
        for (let n = 3 + Math.floor(random() * 25); n > 0; n--, t += every) {
          ops.push({ t: cycles(t), do: "read", pin: input, kind: "gate", line: middle, trips });
        }
        return t;
      },
    };
  }

  /** A pulled-up line with logic on it that a pin holds low, for a moment or for many steps, then lets go and reads. */
  function bus(): Group {
    const [pin, answer, u, pull] = [pinFrom(free), pinFrom(free), inverters(), resistor(4700)];
    wire(board, pin, pull, "a"); wire(pull, "b", board, "5v"); wire(board, pin, u, "1a"); wire(u, "1y", board, answer);
    sure.add(answer);
    return {
      act(at, reads) {
        drive(at, pin, "out-low");
        let t = at + pick([5e-6, 1e-4, 1.8e-2]);
        if (reads && random() < 0.5) read(t - 2.5e-7, answer, "gate");
        drive(t, pin, "input");
        for (let n = reads ? 1 + Math.floor(random() * 6) : 0; n > 0; n--) read((t += pick([2.5e-7, 2e-5, 3e-4])), pick([pin, answer]), "gate");
        return t;
      },
    };
  }

  /** A counter clocked by a pin, or through an inverter; it may clear itself at ten, and be read through inverters. */
  function counter(): Group {
    const u = supplied("74ls161", "/clr,clk,/load,enp,ent,a,b,c,d,qa,qb,qc,qd,rco,gnd,vcc");
    for (const pin of ["/load", "enp", "ent"]) wire(board, "5v", u, pin);
    for (const pin of ["a", "b", "c", "d"]) wire(board, "gnd", u, pin);
    if (random() < 0.4) {
      const nand = supplied("74ls00", "1a,1b,1y,2a,2b,2y,gnd,3y,3a,3b,4y,4a,4b,vcc");
      wire(u, "qb", nand, "1a"); wire(u, "qd", nand, "1b"); wire(nand, "1y", u, "/clr");
    } else wire(board, "5v", u, "/clr");
    const clock = pinFrom(free);
    if (random() < 0.3) {
      const inverter = inverters();
      wire(board, clock, inverter, "1a"); wire(inverter, "1y", u, "clk");
    } else wire(board, clock, u, "clk");
    const behind = random() < 0.4 ? inverters() : null;
    const outputs = ["qa", "qb", "qc", "qd"].slice(0, 1 + Math.floor(random() * 4)).map((q, i) => {
      const pin = pinFrom(freeAnalog.length > 0 ? freeAnalog : free);
      if (behind !== null) {
        wire(u, q, behind, `${i + 1}a`); wire(behind, `${i + 1}y`, board, pin);
      } else wire(u, q, board, pin);
      sure.add(pin);
      return pin;
    });
    return {
      act(at, reads) {
        let t = at;
        const gap = pick([1e-6, 1e-6, 2e-5]);
        for (let k = pick([1, 1, 3, 19, 60]); k > 0; k--) {
          drive(t, clock, "out-high");
          drive((t += gap), clock, "out-low");
          t += gap;
        }
        if (reads) {
          t += pick([0, 0, 3e-5, 1.2e-3]);
          for (const pin of outputs) read((t += 2.5e-7), pin, "counter");
        }
        return t;
      },
    };
  }

  /**
   * A comparator where an op-amp belongs, with a follower in its feedback: it changes its mind at every solve. What it
   * gives is not checked, but it is not to disturb the groups beside it.
   */
  function chatterer(): Group {
    const [out, sense] = [pinFrom(free), pinFrom(freeAnalog.length > 0 ? freeAnalog : free)];
    const [u, follower] = [part("lm393", "1,2,3,4,5,6,7,8"), part("bjt_npn", "c,b,e", { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1 })];
    // The follower's current is limited, or charging its capacitor would pull the board's supply down.
    const [upper, lower, pull, load, limit] = [resistor(10_000), resistor(10_000), resistor(4700), resistor(470), resistor(100)];
    wire(board, "5v", u, "8"); wire(board, "gnd", u, "4");
    wire(board, out, upper, "a"); wire(upper, "b", u, "3"); wire(u, "3", lower, "a"); wire(lower, "b", board, "gnd");
    wire(board, "5v", pull, "a"); wire(pull, "b", u, "1"); wire(u, "1", follower, "b"); wire(board, "5v", limit, "a"); wire(limit, "b", follower, "c");
    wire(follower, "e", u, "2"); wire(follower, "e", load, "a"); wire(load, "b", board, "gnd"); wire(follower, "e", board, sense);
    if (random() < 0.5) {
      const c = part("capacitor", "a,b", { capacitance: between(1e-7, 1e-5) });
      wire(follower, "e", c, "a"); wire(c, "b", board, "gnd");
    }
    return {
      act(at, reads) {
        drive(at, out, "out-low");
        drive(at + 2e-6, out, "out-high");
        if (reads) ops.push({ t: cycles(at + 5e-6), do: sense.startsWith("a") ? "adc" : "read", pin: sense, kind: "rc", loose: true });
        return at + 5e-6;
      },
    };
  }

  /** Two columns scanned over two rows of buttons with the rows pulled up, or a jumper. */
  function contacts(): Group {
    if (random() < 0.3) {
      const [out, input] = [pinFrom(free), pinFrom(free)];
      const r = resistor(220);
      wire(board, out, r, "a"); wire(r, "b", board, input);
      let high = false;
      return {
        act(at, reads) {
          high = !high;
          drive(at, out, high ? "out-high" : "out-low");
          if (reads) read(at + 2.5e-7, input, "contacts");
          return at + 2.5e-7;
        },
      };
    }
    const [columns, rows] = [[pinFrom(free), pinFrom(free)], [pinFrom(free), pinFrom(free)]];
    for (const column of columns) {
      for (const row of rows) {
        const button = part("push_button", "a,b", { closed: random() < 0.4 ? 1 : 0 });
        wire(board, row, button, "a"); wire(button, "b", board, column);
      }
    }
    for (const row of rows) drive(0, row, "input-pullup");
    return {
      act(at, reads) {
        let t = at;
        for (const column of columns) {
          drive(t, column, "out-low");
          if (reads) for (const row of rows) read((t += 2.5e-7), row, "contacts");
          drive((t += 2.5e-7), column, "input");
          t += 2.5e-7;
        }
        return t;
      },
    };
  }

  /**
   * A counter clocked by a pin with a capacitor on it, by a resistor that charges one, or by another counter whose
   * output has one. The pulses are long enough to get through, or so short that the capacitor swallows them.
   */
  function slowClock(): Group {
    const counting = (): string => {
      const u = supplied("74ls161", "/clr,clk,/load,enp,ent,a,b,c,d,qa,qb,qc,qd,rco,gnd,vcc");
      for (const pin of ["/clr", "/load", "enp", "ent"]) wire(board, "5v", u, pin);
      for (const pin of ["a", "b", "c", "d"]) wire(board, "gnd", u, pin);
      return u;
    };
    const [clock, id, c] = [pinFrom(free), counting(), between(1e-11, 1e-6)];
    const through = pick(["pin", "resistor", "counter"]);
    let ohms = 40;
    if (through === "resistor") {
      ohms = 1000;
      const r = resistor(ohms);
      wire(board, clock, r, "a"); wire(r, "b", id, "clk");
    } else if (through === "counter") {
      const first = counting();
      wire(board, clock, first, "clk"); wire(first, "qa", id, "clk");
    } else wire(board, clock, id, "clk");
    const [cap, tau] = [part("capacitor", "a,b", { capacitance: c }), ohms * c];
    wire(cap, "a", id, "clk"); wire(cap, "b", board, "gnd");
    const clocks = { id };
    return {
      act(at) {
        const settled = Math.max(12 * tau, 1.25e-7);
        const swallowed = through !== "counter" && tau > 5e-6 && random() < 0.5;
        const [high, low] = swallowed ? [tau / 40, settled] : [settled * pick([1, 1, 3]), settled * pick([1, 1, 3])];
        let t = at;
        for (let k = pick([1, 1, 2, 5, 17]); k > 0; k--) {
          ops.push({ t: cycles(t), do: "drive", pin: clock, state: "out-high", clocks });
          ops.push({ t: cycles((t += high)), do: "drive", pin: clock, state: "out-low", clocks });
          t += low;
        }
        return t;
      },
    };
  }

  const groups: Array<{ group: Group; readsOf: number }> = [];
  if (clocks) for (let n = pick([1, 1, 2]); n > 0; n--) groups.push({ group: slowClock(), readsOf: 0 });
  let chatters = false;
  for (let n = 1 + Math.floor(random() * 5); n > 0 && free.length >= 4; n--) {
    // Some are read each time and some hardly ever.
    if (!chatters && random() < 0.12) {
      chatters = true;
      groups.push({ group: chatterer(), readsOf: 0.5 });
      continue;
    }
    groups.push({ group: pick([line, line, sensor, gates, delay, bus, counter, counter, contacts])(), readsOf: pick([1, 1, 0.5, 0.08]) });
  }
  // Long enough after power comes on for every line to have settled, or for the board's steps to be kept no longer.
  const start = random() < 0.5 ? 8e-3 * (1 + random()) : LATE_S * (1.05 + 0.05 * random());
  let t = start;
  while (t - start < durationS) {
    const { group, readsOf } = pick(groups);
    const from = ops.length;
    const done = group.act(t, random() < readsOf);
    for (const op of ops.slice(from)) op.group = group;
    t = done + pick([1e-6, 2e-5, 2e-4, 1.3e-3, 4e-3]) * (0.5 + random());
  }
  ops.sort((a, b) => a.t - b.t);
  return { board, ops, sure };
}

function engineFor({ circuit, boards }: PinProgram, synced: boolean, records = true): { engine: SimEngine; mcus: ScriptedMcu[] } {
  const engine = new SimEngine();
  engine.load(circuit);
  const { arduinos } = (engine as unknown as { state: { arduinos: Map<string, MicrocontrollerCore> } }).state;
  const mcus = boards.map(({ board, ops }) => {
    const mcu = new ScriptedMcu(ops, synced, records);
    arduinos.set(board, mcu);
    return mcu;
  });
  return { engine, mcus };
}

/** What each board reads, which reads are too close to call, and the edges it is fed. */
type Outcome = ReadonlyArray<{ reads: Read[]; unsure: ReadonlySet<number>; edges: Map<string, number> }>;

const countOf = (engine: SimEngine, { id }: Counter): number => engine.getIcState(id)?.count ?? 0;

/** The program with a step ending at each drive and read, and finer ones as parts settle after it. */
function reference(program: PinProgram): { outcome: Outcome; counts: Map<Counter, number> } {
  const { engine, mcus } = engineFor(program, false, false);
  const unsureCounts = new Set<Counter>();
  const unsure = mcus.map((mcu, i) => {
    const reads = new Set<number>();
    const near = (pin: string, thresholds: readonly number[]) => {
      const volts = engine.getNetV()[engine.getNetIdForPin(program.boards[i]!.board, pin)!] ?? 0;
      return thresholds.some((threshold) => Math.abs(volts - threshold) < TOLERANCE_V);
    };
    // A line that turned back close to a gate's threshold: whether the gate moved is in doubt until the line turns again.
    const doubts = new Set<string>();
    mcu.onOp = (op) => {
      if (op.do === "drive") {
        if (op.clocks !== undefined) {
          const volts = engine.getNetV()[engine.getNetIdForPin(op.clocks.id, "clk")!] ?? 0;
          if (volts > CLOCK_V[0]! - TOLERANCE_V && volts < CLOCK_V[1]! + TOLERANCE_V) unsureCounts.add(op.clocks);
        }
        if (op.line === undefined) return;
        if (near(op.line, op.trips!)) doubts.add(op.line);
        else doubts.delete(op.line);
      } else if (op.loose || (op.line !== undefined ? doubts.has(op.line) || near(op.line, op.trips!) : op.kind === "rc" && op.do === "read" && near(op.pin, [THRESHOLD_V]))) {
        reads.add(mcu.reads.length);
      }
    };
    return reads;
  });
  engine.step(1e-9);
  if (!engine.lastConverged) throw new Unsolvable("the circuit does not solve");
  const times = program.boards.flatMap(({ ops }) => ops.map(({ t }) => t));
  let now = 1e-9;
  for (const stop of [...new Set([...times, program.durationS])].sort((a, b) => a - b)) {
    let h = 1e-9;
    while (stop - now > 1e-12) {
      const event = engine.nextScheduledEventTime();
      const lands = event !== null && event - engine.simTime <= h;
      let step = Math.min(lands ? Math.max(event - engine.simTime, 1e-12) : h, stop - now);
      if (stop - now - step < 5e-10) step = stop - now;
      engine.step(step);
      if (!engine.lastConverged) throw new Unsolvable("the circuit does not solve");
      now += step;
      if (mcus.some(({ ranForS }) => Math.abs(ranForS - now) > 1e-9)) throw new Unsolvable("a board lost its power");
      h = lands ? 1e-9 : Math.min(h * 1.5, 1e-3);
    }
  }
  return {
    outcome: mcus.map(({ reads, edges }, i) => ({ reads, unsure: unsure[i]!, edges })),
    counts: new Map(program.counters.filter((counter) => !unsureCounts.has(counter)).map((counter) => [counter, countOf(engine, counter)])),
  };
}

export interface Score {
  /** Reads the reference is clear about, and those that differ from it, by wiring. */
  readonly reads: Record<WiringKind, number>;
  readonly wrong: Record<WiringKind, number>;
  /**
   * Those left out of both, and how many of them differ: reads in the first step in which a late program drives some
   * wiring and then looks at it, for which the engine has no start to go back to. The next step has those drives before its own, up to that step's
   * length late: a slow line's reads count until it has settled from that, and any if a shorter step may not fit them.
   */
  first: number;
  firstWrong: number;
  /** Also left out of those: reads in a step whose drives took all the solves a board may ask for, and how many differ. */
  capped: number;
  cappedWrong: number;
  /** Edges fed to the sure inputs beyond those the reference has. */
  falseEdges: number;
  /** Counters clocked by a wire with a capacitor that the reference is clear about, and those that hold another count. */
  counters: number;
  miscounted: number;
  solves: number;
}

export const emptyScore = (): Score => ({
  reads: { rc: 0, gate: 0, counter: 0, contacts: 0 }, wrong: { rc: 0, gate: 0, counter: 0, contacts: 0 }, first: 0, firstWrong: 0,
  capped: 0, cappedWrong: 0, falseEdges: 0, counters: 0, miscounted: 0, solves: 0,
});

export function add(total: Score, score: Score): void {
  for (const kind of Object.keys(score.reads) as WiringKind[]) {
    total.reads[kind] += score.reads[kind];
    total.wrong[kind] += score.wrong[kind];
  }
  total.first += score.first;
  total.firstWrong += score.firstWrong;
  total.capped += score.capped;
  total.cappedWrong += score.cappedWrong;
  total.falseEdges += score.falseEdges;
  total.counters += score.counters;
  total.miscounted += score.miscounted;
  total.solves += score.solves;
}

/** Step lengths from 1 us to 1 ms, as a host that adapts its step might take them. */
export function anyStep(seed: number): () => number {
  const random = randomOf(seed);
  return () => 1e-6 * 1000 ** random();
}

/**
 * Runs a program in steps of `h` seconds, or of random lengths, and scores what it read against the reference, whose
 * answer is worked out once.
 */
export class PinReadCheck {
  private readonly expected: Outcome;
  private readonly counts: ReadonlyMap<Counter, number>;

  /** `against`: the program on wiring that ought to give it the same reads, which the reference is taken from instead. */
  constructor(private readonly program: PinProgram, against = program) {
    ({ outcome: this.expected, counts: this.counts } = reference(against));
  }

  /**
   * `reloadEvery`: after so many steps the circuit is loaded again, as an editor does when a part is touched. Not
   * between a late program's first step on some wiring and the next, which places that one's drives: load() has a solve
   * of its own, and it passes them all to the chips at once.
   */
  run(h: number | (() => number), synced = true, reloadEvery = Infinity): Score {
    const { engine, mcus } = engineFor(this.program, synced);
    let [stepEnd, stepLength, steps, placedBy] = [0, 0, 0, 0];
    const firsts = mcus.map((mcu) => {
      const reads = new Set<number>();
      /** Until when each group's reads count as its first. */
      const first = new Map<Group, number>();
      mcu.onOp = ({ do: what, group, t, kind }: Op & { kind?: WiringKind }) => {
        if (group === undefined) return;
        if (what === "drive") {
          // The board's step ends where the circuit's does, or a few cycles on.
          if (t <= LATE_S || first.has(group)) return;
          placedBy = stepEnd + stepLength;
          first.set(group, stepEnd + (group.tau === undefined && typeof h === "number" ? 0 : stepLength) + (group.tau ?? 0) * SETTLED_TAUS);
        } else if (kind !== "contacts" && t < (first.get(group) ?? 0)) reads.add(mcu.reads.length);
      };
      return reads;
    });
    const inside = engine as unknown as { _pinSyncs: ReadonlyMap<string, { solves: number; cap: number }> };
    const capped = mcus.map(() => new Set<number>());
    for (let failed = 0; engine.simTime < this.program.durationS;) {
      const step = typeof h === "number" ? h : h();
      [stepEnd, stepLength] = [engine.simTime + step + 3 * CYCLE_S, step];
      const readBefore = mcus.map(({ reads }) => reads.length);
      engine.step(step);
      this.program.boards.forEach(({ board }, i) => {
        const sync = inside._pinSyncs.get(board);
        if (sync === undefined || sync.solves < sync.cap) return;
        for (let read = readBefore[i]!; read < mcus[i]!.reads.length; read++) capped[i]!.add(read);
      });
      if (++steps % reloadEvery === 0 && engine.simTime >= placedBy) engine.load(this.program.circuit);
      if (engine.lastConverged) failed = 0;
      else if (++failed > 100) throw new Error("the circuit does not solve");
    }
    const score = emptyScore();
    score.solves = engine.electricalSolveCount;
    for (const [counter, count] of this.counts) {
      score.counters++;
      if (countOf(engine, counter) !== count) score.miscounted++;
    }
    mcus.forEach((mcu, board) => {
      const { reads, unsure, edges } = this.expected[board]!;
      reads.forEach(({ kind, analog, value }, i) => {
        if (unsure.has(i)) return;
        const got = mcu.reads[i]!.value;
        const wrong = analog ? Math.abs(got - value) > TOLERANCE_V : got !== value;
        if (firsts[board]!.has(i)) {
          score.first++;
          if (wrong) score.firstWrong++;
          return;
        }
        if (capped[board]!.has(i)) {
          score.capped++;
          if (wrong) score.cappedWrong++;
          return;
        }
        score.reads[kind]++;
        if (wrong) score.wrong[kind]++;
      });
      for (const pin of this.program.boards[board]!.sure) {
        score.falseEdges += Math.max(0, (mcu.edges.get(pin) ?? 0) - (edges.get(pin) ?? 0));
      }
    });
    return score;
  }
}
