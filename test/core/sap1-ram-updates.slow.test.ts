/**
 * RAMUPD on the SAP-1: the ramUpdates stream of a program load keyed in on
 * the board's own switches, classic against the core, and a running program
 * that never writes its RAM reporting nothing.
 *
 * THE BOARD is the perf tools' SAP-1 (scripts/perf/boards.ts), frozen
 * display, ideal supply, loaded from `BROWNOUT_SAP1_BOARDS` (default the perf
 * directory); without it the suite is skipped and says so. Its program mode
 * (the generator's gen-sap1.mjs): the PROG switch open selects the DIP
 * switches through the 74LS157 muxes, DIPA the address and DIPD the data
 * byte, and the WR_BTN push button drives the RAMs' /we. A DIP position
 * that is closed grounds its pulled-up line, so a 1 bit is an OPEN position.
 * The byte's low nibble goes to `bench.ramLo`, the high to `bench.ramHi`.
 */
import fs from "node:fs";
import path from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";
import { DEFAULT_GENERATOR, defaultBoardsDir, loadSap1, sap1BoardFiles, withProgramInRam, type Sap1Circuit } from "../../scripts/perf/boards.js";

const BOARDS_DIR = process.env.BROWNOUT_SAP1_BOARDS ?? defaultBoardsDir();

function findBoard(): Sap1Circuit | null {
  const file = path.join(BOARDS_DIR, "sap1-max-ideal-frozen.sim.json");
  if (!fs.existsSync(file) && !fs.existsSync(DEFAULT_GENERATOR)) return null;
  const frozen = sap1BoardFiles({ boardsDir: BOARDS_DIR, power: "ideal" }).find((b) => b.variant === "frozen");
  return frozen ? loadSap1(frozen.file) : null;
}

const base = findBoard();
if (!base) console.warn(`sap1-ram-updates: SKIPPED. No SAP-1 board in ${BOARDS_DIR}; set BROWNOUT_SAP1_BOARDS.`);

/** The component whose pin `pin` sits on the generator's net `net`. */
function onNet(circuit: Sap1Circuit, kind: string, pin: string, net: string): string {
  const netNames = (circuit.bench as Sap1Circuit["bench"] & { netNames: Record<string, string> }).netNames;
  const hits = circuit.components.filter((c) => c.kind === kind && netNames[`${c.id}.${pin}`] === net);
  if (hits.length !== 1) throw new Error(`${hits.length} ${kind} with ${pin} on ${net}, expected 1`);
  return hits[0]!.id;
}

function withParams(circuit: Sap1Circuit, id: string, params: Record<string, number>): Sap1Circuit {
  const next = structuredClone(circuit);
  const comp = next.components.find((x) => x.id === id)!;
  comp.params = { ...comp.params, ...params };
  return next;
}

/** DIP positions for `value` over `bits` lines: closed (1) grounds the line, so a 1 bit is open. */
function dipFor(value: number, bits: number): Record<string, number> {
  return Object.fromEntries(Array.from({ length: bits }, (_, j) => [`sw${j + 1}`, (value >> j) & 1 ? 0 : 1]));
}

type Updates = Record<string, number[]>;

function take(runner: HeadlessRunner): Updates {
  return Object.fromEntries(Object.entries(runner.takeRamUpdates()).map(([id, words]) => [id, Array.from(words)]));
}

/** The bytes keyed in: address to byte. */
const KEYED: ReadonlyArray<readonly [number, number]> = [
  [3, 0xa5],
  [12, 0x3c],
];
const PHASE_S = 5e-4;

/** Keys KEYED in on `engine` in program mode, taking the updates after each phase. */
function programLoadStream(board: Sap1Circuit, engine: "classic" | "core"): Updates[] {
  const prog = onNet(board, "switch", "a", "PROG");
  const dipA = onNet(board, "dip_switch", "a1", "DIPA0");
  const dipD = onNet(board, "dip_switch", "a1", "DIPD0");
  const button = onNet(board, "push_button", "a", "WR_BTN");
  let c = withParams(board, prog, { closed: 0 });
  const runner = new HeadlessRunner({ engine });
  runner.load(c);
  expect(runner.activeEngine).toBe(engine);
  const stream: Updates[] = [];
  const phase = () => {
    runner.run({ durationS: PHASE_S, maxSteps: 1e8 });
    stream.push(take(runner));
  };
  phase();
  for (const [addr, byte] of KEYED) {
    c = withParams(withParams(c, dipA, dipFor(addr, 4)), dipD, dipFor(byte, 8));
    runner.load(c);
    phase();
    c = withParams(c, button, { closed: 1 });
    runner.load(c);
    phase();
    c = withParams(c, button, { closed: 0 });
    runner.load(c);
    phase();
  }
  return stream;
}

describe.skipIf(!base)("RAMUPD on the SAP-1", () => {
  beforeAll(async () => {
    await initCore();
  });

  it("a program keyed in on the switches gives the same ramUpdates stream on both engines, with the keyed words", () => {
    const board = base!;
    const classic = programLoadStream(board, "classic");
    const core = programLoadStream(board, "core");
    expect(core).toEqual(classic);
    // The board starts blank (0xF everywhere): each keyed byte lands at its
    // address, low nibble in ramLo and high in ramHi, and nothing else
    // changes. The last update of each chip holds every byte keyed so far.
    const last = (id: string) => classic.filter((u) => u[id]).at(-1)?.[id];
    const expected = (shift: number) => Array.from({ length: 16 }, (_, a) => ((KEYED.find(([k]) => k === a)?.[1] ?? 0xff) >> shift) & 0xf);
    expect(last(board.bench.ramLo)).toEqual(expected(0));
    expect(last(board.bench.ramHi)).toEqual(expected(4));
    // Each write is handed out once: two updates per chip in all (0xA5's and
    // 0x3C's nibbles differ from the blank 0xF at both addresses).
    for (const id of [board.bench.ramLo, board.bench.ramHi]) expect(classic.filter((u) => u[id]).length).toBe(2);
  });

  it("a running program that never writes its RAM reports nothing on either engine", () => {
    // The generator's up/down counter has no STA: its RAMs are only read.
    const board = withProgramInRam(base!);
    for (const engine of ["classic", "core"] as const) {
      const runner = new HeadlessRunner({ engine });
      runner.load(board);
      for (let k = 0; k < 4; k++) {
        runner.run({ durationS: 2e-3, maxSteps: 1e8 });
        expect(take(runner)).toEqual({});
      }
    }
  });
});
