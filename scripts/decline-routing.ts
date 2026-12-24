/**
 * DECLINE1: what a caller gets on every corpus board from HeadlessRunner's engine selection. Each board is loaded
 * and run twice, on the default engine (`"classic"`, the default since the option existed) and on `"auto"`, and
 * counted as: ran on the core, fell back to classic (by reason class, at load or mid-run), or failed (load() or run()
 * threw). A board that runs on the default and fails on `"auto"` is a defect of the selection; one that fails on
 * both fails on classic itself, which no engine selection changes.
 *
 *   pnpm exec tsx scripts/decline-routing.ts [--json <path>] [--seconds <s>] [--corpus <dir>]... [<boards-dir>...]
 *
 * Sources as scripts/decline-census.ts: brownout's own fixtures (always), manifest corpora (`--corpus`, and
 * BROWNOUT_CORE_CORPUS), and directories of `*.sim.json` boards. Prints counts and ids only, never circuit content.
 */
import fs from "node:fs";
import { createRequire } from "node:module";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { initCore } from "../src/core/wasm.js";
import { HeadlessRunner } from "../src/host/headless.js";
import { setAvr8Module } from "../src/sim/engine/mcu.js";
import type { PartDefinition } from "../src/circuit/types.js";
import { getPartLibrary, setPartLibrary } from "../src/parts/part-library.js";
import type { SimCircuit } from "../src/sim/engine/sim-engine.js";
import { loadBrownoutFixtureCorpus } from "../test/core/equivalence/brownout-fixtures.js";
import { loadBoardsDir } from "../test/core/equivalence/census.js";
import { reasonClass } from "../test/core/equivalence/decline.js";
import { loadExternalCorpus, parseCorpusDirsEnv } from "../test/core/equivalence/external-corpus.js";
import { loadSkeletonCorpus } from "../test/core/equivalence/skeleton-fixtures.js";
import { loadSyntheticCorpus } from "../test/core/equivalence/synthetic-fixtures.js";

const argv = process.argv.slice(2);
const corpusDirs = parseCorpusDirsEnv(process.env.BROWNOUT_CORE_CORPUS);
const boardDirs: string[] = [];
let jsonPath: string | undefined;
let seconds = 2e-3;
for (let i = 0; i < argv.length; i++) {
  const arg = argv[i]!;
  if (arg === "--corpus") corpusDirs.push(argv[++i]!);
  else if (arg === "--json") jsonPath = argv[++i];
  else if (arg === "--seconds") seconds = Number(argv[++i]);
  else if (arg.startsWith("--")) throw new Error(`decline-routing: unknown flag ${arg}`);
  else boardDirs.push(arg);
}

type Outcome =
  | { readonly state: "core" }
  | { readonly state: "classic"; readonly at: "load" | "mid-run" | "default"; readonly reasons: readonly string[] }
  | { readonly state: "failed"; readonly stage: "load" | "run"; readonly error: string };

interface Row {
  readonly source: string;
  readonly id: string;
  readonly classic: Outcome;
  readonly auto: Outcome;
  readonly classicHitMinStep: boolean;
  readonly autoHitMinStep: boolean;
}

function message(error: unknown): string {
  return (error instanceof Error ? error.message : String(error)).split("\n")[0]!.slice(0, 200);
}

function drive(circuit: SimCircuit, engine: "classic" | "auto"): { outcome: Outcome; hitMinStep: boolean } {
  const runner = new HeadlessRunner(engine === "classic" ? {} : { engine });
  try {
    runner.load(circuit);
  } catch (error) {
    return { outcome: { state: "failed", stage: "load", error: message(error) }, hitMinStep: false };
  }
  const loadEngine = runner.activeEngine;
  const loadReasons = [...runner.engineFallbackReasons];
  let hitMinStep = false;
  try {
    hitMinStep = runner.run({ durationS: seconds, maxSteps: 200_000 }).hitMinStep;
  } catch (error) {
    return { outcome: { state: "failed", stage: "run", error: message(error) }, hitMinStep: false };
  }
  if (engine === "classic") return { outcome: { state: "classic", at: "default", reasons: [] }, hitMinStep };
  if (loadEngine === "classic") return { outcome: { state: "classic", at: "load", reasons: loadReasons }, hitMinStep };
  if (runner.activeEngine === "classic") return { outcome: { state: "classic", at: "mid-run", reasons: [...runner.engineFallbackReasons] }, hitMinStep };
  return { outcome: { state: "core" }, hitMinStep };
}

const rows: Row[] = [];
function runAll(source: string, entries: readonly { readonly id: string; readonly circuit: SimCircuit }[]): void {
  for (const { id, circuit } of entries) {
    const classic = drive(circuit, "classic");
    const auto = drive(circuit, "auto");
    rows.push({ source, id, classic: classic.outcome, auto: auto.outcome, classicHitMinStep: classic.hitMinStep, autoHitMinStep: auto.hitMinStep });
  }
}

await initCore();
// Classic co-simulates an Uno or Nano through the optional avr8js peer (the core has its own AVR).
setAvr8Module(createRequire(path.join(path.dirname(fileURLToPath(import.meta.url)), "..", "package.json"))("avr8js"));
runAll("brownout-fixture", loadBrownoutFixtureCorpus().map(({ entry, circuit }) => ({ id: entry.name, circuit })));
runAll("synthetic", loadSyntheticCorpus().map(({ entry, circuit }) => ({ id: entry.name, circuit })));
runAll("skeleton", loadSkeletonCorpus().map(({ entry, circuit }) => ({ id: entry.name, circuit })));
for (const dir of boardDirs) runAll(`boards:${dir}`, loadBoardsDir(dir));
const previous = getPartLibrary();
try {
  for (const dir of corpusDirs) {
    const corpus = loadExternalCorpus(dir);
    setPartLibrary([...corpus.parts] as PartDefinition[]);
    runAll(`corpus:${dir}`, corpus.entries.map(({ entry, circuit }) => ({ id: entry.name, circuit })));
  }
} finally {
  setPartLibrary([...previous] as PartDefinition[]);
}

const bump = (map: Map<string, number>, key: string) => map.set(key, (map.get(key) ?? 0) + 1);
const perSource = new Map<string, { n: number; core: number; classic: number; failed: number }>();
const byReason = new Map<string, number>();
const defects: string[] = [];
const classicFailures: string[] = [];
const minStepDiffers: string[] = [];
for (const row of rows) {
  const s = perSource.get(row.source) ?? { n: 0, core: 0, classic: 0, failed: 0 };
  s.n++;
  if (row.auto.state === "core") s.core++;
  else if (row.auto.state === "classic") {
    s.classic++;
    for (const r of new Set(row.auto.reasons.map(reasonClass))) bump(byReason, `${row.auto.at}: ${r}`);
  } else s.failed++;
  perSource.set(row.source, s);
  if (row.classic.state === "failed") classicFailures.push(`${row.source} ${row.id}: ${row.classic.stage}: ${row.classic.error}`);
  if (row.auto.state === "failed" && row.classic.state !== "failed") defects.push(`${row.source} ${row.id}: ${row.auto.stage}: ${row.auto.error}`);
  if (row.autoHitMinStep !== row.classicHitMinStep) minStepDiffers.push(`${row.source} ${row.id}: classic hitMinStep=${row.classicHitMinStep}, auto=${row.autoHitMinStep} (${row.auto.state})`);
}

const total = rows.length;
const core = rows.filter((r) => r.auto.state === "core").length;
const failed = rows.filter((r) => r.auto.state === "failed").length;
const lines = [
  `Decline routing over ${seconds} s of simulated time: ${total} boards. On "auto": ${core} on the core, ${total - core - failed} on classic, ${failed} failed.`,
  `On the default engine ("classic"): ${total - classicFailures.length} ran, ${classicFailures.length} failed.`,
  "",
  "Per source (boards, core, classic, failed) on \"auto\"",
  ...[...perSource].map(([k, v]) => `  ${k.padEnd(60)} ${String(v.n).padStart(4)} ${String(v.core).padStart(4)} ${String(v.classic).padStart(4)} ${String(v.failed).padStart(4)}`),
  "",
  "Classic fallback on \"auto\" per reason class (a board counts once per class)",
  ...[...byReason].sort((a, b) => b[1] - a[1] || a[0].localeCompare(b[0])).map(([k, v]) => `  ${String(v).padStart(4)}  ${k}`),
  "",
  `DEFECTS (runs on the default engine, fails on "auto"): ${defects.length}`,
  ...defects.map((d) => `  ${d}`),
  `Fails on the default engine too: ${classicFailures.length}`,
  ...classicFailures.map((d) => `  ${d}`),
  `hitMinStep differs between the engines: ${minStepDiffers.length}`,
  ...minStepDiffers.map((d) => `  ${d}`),
];
process.stdout.write(`${lines.join("\n")}\n`);
if (jsonPath) fs.writeFileSync(jsonPath, `${JSON.stringify(rows, null, 2)}\n`);
