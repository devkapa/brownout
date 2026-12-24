/**
 * Loops of logic gates with nothing but gate delay in them: latches, ring
 * oscillators, an inverter wired to itself.
 *
 * A combinational output normally holds a remembered level and moves a
 * propagation delay after its inputs, so a loop closes through time. That
 * leaves two places where every gate of a loop moves at once. An output has
 * no remembered level until its first solved step, and Newton then reads it
 * straight from the iterate; and two identical gates released together stay
 * in step for ever. Real gates are never exactly matched, so one of them
 * goes first. relaxGateLoops decides which, and tells a loop that settles
 * from one that has no stable state at all.
 */

/** The outputs of a circuit and the solve that ties them together. */
export interface GateLoopSystem {
  /** Every output that may move, in the order ties are broken. */
  readonly outputs: readonly string[];
  /** How long after its inputs an output moves. Only the ratios matter. */
  delay(output: string): number;
  /** What is left of that delay, for an output that was already about to move. */
  pending(output: string): number | undefined;
  getLevel(output: string): boolean;
  setLevel(output: string, high: boolean): void;
  /** Solve the circuit with every output held at its level. False when that does not converge. */
  solve(): boolean;
  /** The outputs whose level is not what their inputs ask for in the last solution. */
  disagreeing(): Iterable<string>;
  /** Called with each solution while the loops that never settle go round. */
  observeFreeRun(): void;
}

export interface GateLoopResult {
  /** Outputs that chase each other when each moves at its delay. Empty: the levels settle on their own. */
  readonly loop: ReadonlySet<string>;
  /** The outputs that keep moving even one at a time: a ring's, and those of the gates it feeds. */
  readonly freeRunning: ReadonlySet<string>;
}

const NONE: ReadonlySet<string> = new Set();

/**
 * Move the outputs of `system` until they agree with their inputs, and leave
 * them at those levels.
 *
 * First each at its own delay, step by step as the engine takes them. In
 * gates without a loop, a change is over once it has passed every output it
 * can reach, so outputs that move for longer than that are in a loop (or fed
 * by one). They then all start LOW, as on a chip that has just been powered,
 * and move one at a time: an output that has just been upset goes before one
 * that was already waiting, and otherwise the earlier in `outputs` goes first.
 * So one change is followed round its loop until it dies out. The start does
 * not depend on where the loop was caught, so neither does the side a latch
 * falls.
 *
 * If the levels come back even so, the outputs that moved are taken to have no
 * state to settle in, though a few contrived loops do have one that only a
 * lucky order reaches. They are parked, so that a latch elsewhere still
 * settles, and at the end everything moves at its own delay once more, to see
 * which outputs follow the parked ones. Free-running outputs are left LOW.
 *
 * Null when a solve fails, or when the budget runs out.
 */
export function relaxGateLoops(system: GateLoopSystem): GateLoopResult | null {
  const { outputs } = system;
  let budget = 256 + 32 * outputs.length;
  const solve = (): boolean => budget-- > 0 && system.solve();
  const flip = (output: string): void => system.setLevel(output, !system.getLevel(output));
  const levels = (): string => outputs.map((output) => (system.getLevel(output) ? "1" : "0")).join("");

  // Delays are counted in steps of a thousandth of the shortest, so that sums of them compare exactly.
  const tick = Math.min(...outputs.map((output) => system.delay(output))) / 1000;
  const delay = (output: string): number => Math.round(system.delay(output) / tick);

  // When nothing waits, the next step is not timed by a gate; any time below the shortest delay will do.
  const LAG = 500;

  /**
   * One step of the engine: solve with the levels as they stand, move the
   * outputs that are due, whatever their inputs now say, and then schedule or
   * call off changes by that same solution. So an output sees another one move
   * a step later, and gates of unlike delay can chase each other in a loop
   * that would settle if they saw it at once. Null when the solve fails.
   */
  let now = 0;
  const due = new Map<string, number>();
  let wrong: Set<string> | null = null;
  const advance = (observe?: () => void): { moved: string[]; settled: boolean } | null => {
    if (wrong === null) {
      if (!solve()) return null;
      observe?.();
      wrong = new Set(system.disagreeing());
    }
    const asked = wrong;
    const moved = [...due.keys()].filter((output) => due.get(output)! <= now);
    for (const output of moved) {
      flip(output);
      due.delete(output);
    }
    for (const output of due.keys()) if (!asked.has(output)) due.delete(output);
    for (const output of asked) {
      if (!moved.includes(output) && !due.has(output)) due.set(output, now + delay(output));
    }
    for (const output of moved) if (!asked.has(output)) due.set(output, now + delay(output));
    if (moved.length > 0) wrong = null;
    now = due.size > 0 ? Math.min(...due.values()) : now + LAG;
    return { moved, settled: moved.length === 0 && asked.size === 0 };
  };

  /** Advance until settled (nothing moving) or going round: the outputs that move, and how long to watch them for. */
  const moveAtDelays = (): { moving: Set<string>; period: number } | null => {
    const seen = new Map<string, number>();
    const moves: { at: number; moved: string[] }[] = [];
    const movers = new Set<string>();
    // The longest a change can take to pass every output that has moved.
    let longest = 0;
    const start = now;
    for (;;) {
      const at = now;
      const step = advance();
      if (step === null) return null;
      if (step.settled) return { moving: new Set(), period: 0 };
      if (step.moved.length === 0) continue;
      for (const output of step.moved) {
        if (!movers.has(output)) longest += delay(output) + LAG;
        movers.add(output);
      }
      moves.push({ at, moved: step.moved });
      const state = `${levels()} ${[...due].map(([output, time]) => `${output} ${time - at}`).sort().join()}`;
      // Rings of different lengths rarely come back all at once. A ring's period is twice its delay.
      const from = seen.get(state) ?? (at - start > 4 * longest ? at - 2 * longest : undefined);
      if (from !== undefined) {
        return { moving: new Set(moves.filter((move) => move.at > from).flatMap((move) => move.moved)), period: at - from };
      }
      seen.set(state, at);
    }
  };

  for (const output of outputs) {
    const left = system.pending(output);
    if (left !== undefined) due.set(output, Math.max(1, Math.round(left / tick)));
  }
  if (due.size > 0) now = Math.min(...due.values());
  const chase = moveAtDelays();
  if (chase === null) return null;
  if (chase.moving.size === 0) return { loop: NONE, freeRunning: NONE };

  const loop = chase.moving;
  for (const output of loop) system.setLevel(output, false);
  const parked = new Set<string>();
  let waiting = new Set<string>();
  let seen = new Map<string, number>();
  let moved: string[] = [];
  for (;;) {
    if (!solve()) return null;
    const wrong = [...system.disagreeing()].filter((output) => !parked.has(output));
    if (wrong.length === 0) break;
    const state = `${levels()} ${wrong.filter((output) => waiting.has(output)).join(" ")}`;
    const first = seen.get(state);
    if (first !== undefined) {
      for (const output of moved.slice(first)) parked.add(output);
      waiting = new Set();
      seen = new Map();
      moved = [];
      continue;
    }
    seen.set(state, moved.length);
    const inLoop = outputs.filter((output) => loop.has(output) && wrong.includes(output));
    // Outputs outside the loop only follow it.
    for (const output of wrong) {
      if (loop.has(output)) continue;
      flip(output);
      if (inLoop.length === 0) moved.push(output);
    }
    if (inLoop.length > 0) {
      const next = inLoop.find((output) => !waiting.has(output)) ?? inLoop[0]!;
      flip(next);
      waiting = new Set(inLoop);
      waiting.delete(next);
      moved.push(next);
    }
  }
  if (parked.size === 0) return { loop, freeRunning: NONE };

  due.clear();
  wrong = null;
  const running = moveAtDelays();
  if (running === null) return null;
  if (running.moving.size === 0) return { loop, freeRunning: NONE };
  for (const end = now + running.period; now < end; ) {
    if (advance(system.observeFreeRun) === null) return null;
  }
  for (const output of running.moving) system.setLevel(output, false);
  return { loop: new Set([...loop, ...running.moving]), freeRunning: running.moving };
}

/**
 * Delay once round the shortest loop through each output that is on one,
 * given the outputs each output drives. Outputs on no loop are absent.
 */
export function shortestGateLoops(
  drives: ReadonlyMap<string, readonly string[]>,
  delay: (output: string) => number,
): Map<string, number> {
  const loops = new Map<string, number>();
  for (const start of drives.keys()) {
    const reached = new Map([[start, 0]]);
    const open = new Set([start]);
    while (open.size > 0) {
      const output = [...open].reduce((a, b) => (reached.get(b)! < reached.get(a)! ? b : a));
      open.delete(output);
      for (const driven of drives.get(output) ?? []) {
        const total = reached.get(output)! + delay(driven);
        if (driven === start) loops.set(start, Math.min(total, loops.get(start) ?? Infinity));
        else if (total < (reached.get(driven) ?? Infinity)) {
          reached.set(driven, total);
          open.add(driven);
        }
      }
    }
  }
  return loops;
}

/**
 * A free-running output's average voltage above its chip's ground: midway
 * between the family's typical unloaded levels. CMOS swings rail to rail.
 * Bipolar TTL does not: TI's SN74LS00 data sheet (SDLS025) gives 3.4 V HIGH
 * at a 5 V supply, two junction drops below it, and 0.25 V LOW.
 */
export function freeRunningLevel(family: string | undefined, vSupply: number): number {
  if (!family?.includes("TTL")) return vSupply / 2;
  const high = Math.max(0, vSupply - 1.6);
  return (high + Math.min(0.25, high)) / 2;
}
