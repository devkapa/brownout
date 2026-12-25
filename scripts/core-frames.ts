/**
 * FRAME1 (release blocker 27): does the core's answer depend on the frame size? Every corpus board the core runs
 * under `"auto"` is run at 1 ms frames, 20 ms frames and one whole-run frame, and the runs are compared at the times
 * they share (test/core/frames/frames.ts: W0 values, exact digital slots, edges within 5 us). No reference engine.
 *
 *   pnpm exec tsx scripts/core-frames.ts [--seconds <s>] [--json <path>] [--only <id,id,...>] [--wasm <file>]
 *                                        [--corpus <dir>]... [<boards-dir>...]
 *
 * Sources as scripts/decline-routing.ts. Exit code 1 when any board's runs differ. Prints ids and readings only, never circuit content.
 */
import fs from "node:fs";
import { createRequire } from "node:module";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { CORE_SUPPORTED_KINDS } from "../src/core/kinds.js";
import { initCore } from "../src/core/wasm.js";
import { setAvr8Module } from "../src/sim/engine/mcu.js";
import type { PartDefinition } from "../src/circuit/types.js";
import { getPartLibrary, setPartLibrary } from "../src/parts/part-library.js";
import type { SimCircuit } from "../src/sim/engine/sim-engine.js";
import { loadBrownoutFixtureCorpus } from "../test/core/equivalence/brownout-fixtures.js";
import { loadBoardsDir } from "../test/core/equivalence/census.js";
import { loadExternalCorpus, parseCorpusDirsEnv } from "../test/core/equivalence/external-corpus.js";
import { loadSkeletonCorpus } from "../test/core/equivalence/skeleton-fixtures.js";
import { loadSyntheticCorpus } from "../test/core/equivalence/synthetic-fixtures.js";
import { compareFrameRuns, describeFinding, runInFrames, type FrameFinding, type FrameRun } from "../test/core/frames/frames.js";

const argv = process.argv.slice(2);
const corpusDirs = parseCorpusDirsEnv(process.env.BROWNOUT_CORE_CORPUS);
const boardDirs: string[] = [];
let jsonPath: string | undefined;
let seconds = 0.2;
let only: Set<string> | undefined;
let wasmPath: string | undefined;
for (let i = 0; i < argv.length; i++) {
  const arg = argv[i]!;
  if (arg === "--corpus") corpusDirs.push(argv[++i]!);
  else if (arg === "--json") jsonPath = argv[++i];
  else if (arg === "--seconds") seconds = Number(argv[++i]);
  else if (arg === "--only") only = new Set(argv[++i]!.split(","));
  else if (arg === "--wasm") wasmPath = argv[++i];
  else if (arg.startsWith("--")) throw new Error(`core-frames: unknown flag ${arg}`);
  else boardDirs.push(arg);
}

const SHARED_S = 0.02;
const FRAMES: readonly (number | null)[] = [1e-3, 20e-3, null];

interface Row {
  readonly source: string;
  readonly id: string;
  readonly kinds: readonly string[];
  readonly route: string;
  readonly wallMs: number;
  /** Digital-trace edges of the 1 ms run (all slots): how much the edge comparison saw. */
  readonly edges: number;
  /** Per compared pair ("1 ms vs 20 ms", "1 ms vs whole"): what differs. */
  readonly findings: Record<string, readonly FrameFinding[]>;
}

const rows: Row[] = [];
function runAll(source: string, entries: readonly { readonly id: string; readonly circuit: SimCircuit }[]): void {
  for (const { id, circuit } of entries) {
    if (only && !only.has(id)) continue;
    const started = performance.now();
    const runs: FrameRun[] = FRAMES.map((frameS) => runInFrames(circuit, { seconds, frameS, sharedS: SHARED_S }));
    const [fine, ...others] = runs as [FrameRun, ...FrameRun[]];
    const findings: Record<string, FrameFinding[]> = {};
    for (const other of others) {
      const f = compareFrameRuns(fine, other);
      if (f.length > 0) findings[`${fine.label} vs ${other.label}`] = f;
    }
    const route = fine.state === "ran" ? "core" : fine.state === "declined" ? `classic:${fine.at}` : "threw";
    const kinds = [...new Set(circuit.components.map((c) => c.kind))].sort();
    const edges = fine.state === "ran" ? [...fine.edges.values()].reduce((n, list) => n + list.length, 0) : 0;
    rows.push({ source, id, kinds, route, wallMs: Math.round(performance.now() - started), edges, findings });
  }
}

// `--wasm`: another build of the core (the gate's red-first proof runs a scratch build through it).
await initCore(wasmPath ? fs.readFileSync(wasmPath) : undefined);
setAvr8Module(createRequire(path.join(path.dirname(fileURLToPath(import.meta.url)), "..", "package.json"))("avr8js"));
const started = performance.now();
runAll("brownout-fixture", loadBrownoutFixtureCorpus().map(({ entry, circuit }) => ({ id: entry.name, circuit })));
runAll("synthetic", loadSyntheticCorpus().map(({ entry, circuit }) => ({ id: entry.name, circuit })));
runAll("skeleton", loadSkeletonCorpus().map(({ entry, circuit }) => ({ id: entry.name, circuit })));
for (const dir of boardDirs) runAll(`boards:${path.basename(dir)}`, loadBoardsDir(dir));
const previous = getPartLibrary();
try {
  for (const dir of corpusDirs) {
    const corpus = loadExternalCorpus(dir);
    setPartLibrary([...corpus.parts] as PartDefinition[]);
    runAll(`corpus:${path.basename(dir)}`, corpus.entries.map(({ entry, circuit }) => ({ id: entry.name, circuit })));
  }
} finally {
  setPartLibrary([...previous] as PartDefinition[]);
}

const onCore = rows.filter((r) => r.route === "core");
const differing = rows.filter((r) => Object.keys(r.findings).length > 0);
const lines = [
  `core-frames: ${rows.length} boards, ${onCore.length} on the core, ${seconds} s each at 1 ms, 20 ms and whole-run frames; ` +
    `${Math.round((performance.now() - started) / 1000)} s wall.`,
  `Kinds on the core boards: ${new Set(onCore.flatMap((r) => r.kinds)).size}; boards with edges: ${onCore.filter((r) => r.edges > 0).length}, ` +
    `${onCore.reduce((n, r) => n + r.edges, 0)} edges compared.`,
  `Core-supported kinds on no core board here: ${[...CORE_SUPPORTED_KINDS].filter((k) => !onCore.some((r) => r.kinds.includes(k))).sort().join(" ") || "none"}`,
  `FRAME-DEPENDENT: ${differing.length}`,
];
for (const r of differing) {
  lines.push(`  ${r.source} ${r.id} [${r.route}] (${r.kinds.join(" ")})`);
  for (const [pair, findings] of Object.entries(r.findings)) {
    lines.push(`    ${pair}: ${findings.length} finding(s)`);
    for (const f of findings.slice(0, 6)) lines.push(`      ${describeFinding(f)}`);
  }
}
const slow = [...rows].sort((a, b) => b.wallMs - a.wallMs).slice(0, 8);
lines.push("Slowest boards (wall ms for the three runs):", ...slow.map((r) => `  ${String(r.wallMs).padStart(7)}  ${r.source} ${r.id}`));
process.stdout.write(`${lines.join("\n")}\n`);
if (jsonPath) fs.writeFileSync(jsonPath, `${JSON.stringify(rows, null, 1)}\n`);
if (differing.length > 0) process.exitCode = 1;
