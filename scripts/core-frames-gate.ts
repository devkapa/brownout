/**
 * FRAME1 gate (`pnpm run test:core-frames`): the core's answer must not depend on the frame size (release blocker 27).
 * Runs, one after another:
 *   1. scripts/core-frames.ts over the corpus (brownout's fixtures, test/fixtures/{arduino-corpus,circuits,
 *      core-hand-judged,census,frames}, plus BROWNOUT_CORE_CORPUS / `--corpus` manifests), 1 s per board;
 *   2. the portable core-suites cases and 3. the not-yet cases, through vitest.core-frames.config.ts.
 * Each compares 1 ms, 20 ms and whole-run frames on the core (test/core/frames/frames.ts). Fails on a finding not in
 * test/core/frames/known.json, on a known one no longer seen, or when a run does not finish.
 *
 *   pnpm exec tsx scripts/core-frames-gate.ts [--out <dir>] [--corpus <dir>]... [--wasm <file>, corpus only]
 *
 * Output goes to a fresh folder under `--out` (default core/target/core-frames, ignored by git).
 */
import { spawnSync } from "node:child_process";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { describeFinding, type FrameFinding } from "../test/core/frames/frames.js";

const ROOT = path.join(path.dirname(fileURLToPath(import.meta.url)), "..");
const argv = process.argv.slice(2);
let outRoot = path.join(ROOT, "core/target/core-frames");
const corpusArgs: string[] = [];
for (let i = 0; i < argv.length; i++) {
  if (argv[i] === "--out") outRoot = path.resolve(argv[++i]!);
  else if (argv[i] === "--corpus" || argv[i] === "--wasm") corpusArgs.push(argv[i]!, argv[++i]!);
  else throw new Error(`core-frames-gate: unknown argument ${argv[i]}`);
}
const out = path.join(outRoot, new Date().toISOString().replace(/[:.]/g, "-"));
fs.mkdirSync(out, { recursive: true });

const started = performance.now();
const problems: string[] = [];
const seen = new Map<string, string>();
const note = (where: string, f: FrameFinding) => {
  const what = f.kind === "value" ? `${f.what} ${f.key}` : "key" in f ? `${f.kind} ${f.key}` : f.kind;
  const key = `${where} :: ${what}`;
  if (!seen.has(key)) seen.set(key, describeFinding(f));
};

const boards = ["arduino-corpus", "circuits", "core-hand-judged", "census", "frames"].map((d) => path.join(ROOT, "test/fixtures", d));
const corpus = spawnSync("pnpm", ["exec", "tsx", "scripts/core-frames.ts", "--seconds", "1", "--json", path.join(out, "corpus.json"), ...corpusArgs, ...boards], {
  cwd: ROOT,
  stdio: ["ignore", "pipe", "inherit"],
  encoding: "utf8",
});
fs.writeFileSync(path.join(out, "corpus.txt"), corpus.stdout ?? "");
if (corpus.status !== 0 && corpus.status !== 1) problems.push(`corpus run did not finish (status ${String(corpus.status)})`);
else {
  for (const row of JSON.parse(fs.readFileSync(path.join(out, "corpus.json"), "utf8")) as { source: string; id: string; findings: Record<string, FrameFinding[]> }[]) {
    for (const findings of Object.values(row.findings)) for (const f of findings) note(`${row.source} ${row.id}`, f);
  }
}
process.stdout.write(corpus.stdout?.split("\n").slice(0, 3).join("\n") + "\n");

for (const set of ["suites", "notyet"] as const) {
  const jsonl = path.join(out, `${set}.jsonl`);
  const run = spawnSync("pnpm", ["exec", "vitest", "run", "-c", "vitest.core-frames.config.ts", "--minWorkers=1", "--maxWorkers=2"], {
    cwd: ROOT,
    env: { ...process.env, CORE_FRAMES_SET: set, CORE_FRAMES_OUT: jsonl },
    stdio: ["ignore", "pipe", "pipe"],
    encoding: "utf8",
  });
  fs.writeFileSync(path.join(out, `${set}.log`), `${run.stdout ?? ""}\n${run.stderr ?? ""}`);
  // The cases' own verdicts are not this gate's (a not-yet case fails by definition); a run that did not finish is.
  const finished = /Test Files /.test(run.stdout ?? "") && fs.existsSync(jsonl);
  if (!finished || (set === "suites" && run.status !== 0)) problems.push(`${set}: vitest status ${String(run.status)}${finished ? "" : ", did not finish"} (${set}.log)`);
  if (!fs.existsSync(jsonl)) continue;
  const lines = fs.readFileSync(jsonl, "utf8").trim().split("\n").filter(Boolean).map((l) => JSON.parse(l) as { file: string; test: string; route?: string; seconds: number; findings?: Record<string, FrameFinding[]> });
  const core = lines.filter((l) => l.route === "core");
  process.stdout.write(`${set}: ${lines.length} engines recorded, ${core.length} re-run on the core, ${core.filter((l) => l.seconds >= 0.02).length} over 20 ms or more\n`);
  for (const l of lines) for (const findings of Object.values(l.findings ?? {})) for (const f of findings) note(`${l.file} > ${l.test}`, f);
}

const known = new Set((JSON.parse(fs.readFileSync(path.join(ROOT, "test/core/frames/known.json"), "utf8")) as { known: string[] }).known);
const fresh = [...seen].filter(([k]) => !known.has(k));
const stale = [...known].filter((k) => !seen.has(k));
const report = [
  `core-frames gate: ${seen.size} frame-dependent finding(s), ${seen.size - fresh.length} known; ${Math.round((performance.now() - started) / 1000)} s wall; logs in ${out}`,
  ...[...seen].map(([k, d]) => `  ${known.has(k) ? "known" : "NEW  "} ${k}: ${d}`),
  ...stale.map((k) => `  STALE ${k}: listed in known.json but not seen (fixed? remove the line)`),
  ...problems.map((p) => `  RUN   ${p}`),
];
fs.writeFileSync(path.join(out, "gate.txt"), `${report.join("\n")}\n`);
process.stdout.write(`${report.join("\n")}\n`);
const green = fresh.length === 0 && stale.length === 0 && problems.length === 0;
process.stdout.write(green ? "core-frames gate green\n" : "core-frames gate RED\n");
process.exitCode = green ? 0 : 1;
