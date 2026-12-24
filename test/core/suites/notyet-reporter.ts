/**
 * NOTYET1's reporter for vitest.core-notyet.config.ts: looks every "not-yet" row of classification.json (both lists)
 * up by exact `(file, full name)`, judges it with notyet-rule.ts, writes the audit table (NOTYET_TABLE=<path>, else
 * stdout) and fails the run naming every case the rule refuses.
 */
import { readFileSync, writeFileSync } from "node:fs";
import path from "node:path";
import { caseFullName } from "./gate-reporter.js";
import { judgeNotYet, notYetFailures, notYetTable, type NotYetOutcome, type NotYetRoute } from "./notyet-rule.js";

interface Row {
  describe?: string;
  name: string;
  status: string;
  kinds?: string[];
}
interface Listed {
  file: string;
  cases: Row[];
}
interface Leaf {
  state: string | undefined;
  errorName?: string;
  errorMessage?: string;
  routes: NotYetRoute[];
}
interface TaskNode {
  name?: unknown;
  tasks?: unknown;
  filepath?: unknown;
  meta?: { coreRoutes?: unknown };
  result?: { state?: unknown; errors?: Array<{ name?: unknown; message?: unknown }> } | null;
}

/** Every not-yet row of both lists, by file. */
export function notYetRows(rootDir: string): Map<string, Row[]> {
  const raw = JSON.parse(readFileSync(path.join(rootDir, "test/core/suites/classification.json"), "utf8")) as { suites: Listed[]; unwired: Listed[] };
  const rows = new Map<string, Row[]>();
  for (const listed of [...raw.suites, ...raw.unwired]) {
    const notYet = listed.cases.filter((row) => row.status === "not-yet");
    if (notYet.length > 0) rows.set(listed.file, notYet);
  }
  return rows;
}

/**
 * The key a row and a test meet on: classification.json writes a nested describe chain with " > " (and one row lost a
 * title's own ">"), vitest joins it with single spaces, so both sides drop ">" and collapse whitespace.
 */
export function matchKey(fullName: string): string {
  return fullName.replace(/>/g, " ").replace(/\s+/g, " ").trim();
}

function collect(node: unknown, prefix: string, out: Map<string, Leaf>, inherited: Leaf | undefined): void {
  if (node === null || typeof node !== "object") return;
  const task = node as TaskNode;
  const name = typeof task.name === "string" ? task.name : "";
  const own = task.result && typeof task.result === "object" ? task.result : undefined;
  const firstError = own?.errors?.[0];
  if (Array.isArray(task.tasks)) {
    // A suite that failed (a beforeAll threw) hands its error to children that report no result of their own.
    const suiteError: Leaf | undefined =
      own?.state === "fail" && firstError
        ? { state: "fail", errorName: String(firstError.name ?? ""), errorMessage: String(firstError.message ?? ""), routes: [] }
        : inherited;
    const childPrefix = prefix ? `${prefix} ${name}` : name;
    for (const child of task.tasks) collect(child, childPrefix, out, suiteError);
    return;
  }
  const fullName = prefix ? `${prefix} ${name}` : name;
  const routes = Array.isArray(task.meta?.coreRoutes) ? (task.meta.coreRoutes as NotYetRoute[]) : [];
  const state = typeof own?.state === "string" ? own.state : undefined;
  if ((state === undefined || state === "skip" || (state === "fail" && !firstError)) && inherited) {
    out.set(matchKey(fullName), { ...inherited, routes });
    return;
  }
  out.set(matchKey(fullName), {
    state,
    errorName: firstError ? String(firstError.name ?? "") : undefined,
    errorMessage: firstError ? String(firstError.message ?? "") : undefined,
    routes,
  });
}

export class NotYetReporter {
  constructor(private readonly rootDir: string) {}

  onFinished(files: unknown[] = []): void {
    const leaves = new Map<string, Map<string, Leaf>>();
    for (const file of files) {
      const task = file as TaskNode;
      if (typeof task.filepath !== "string") continue;
      const rel = path.relative(this.rootDir, task.filepath).split(path.sep).join("/");
      const byName = new Map<string, Leaf>();
      if (Array.isArray(task.tasks)) for (const child of task.tasks) collect(child, "", byName, undefined);
      leaves.set(rel, byName);
    }
    const outcomes: NotYetOutcome[] = [];
    for (const [file, rows] of notYetRows(this.rootDir)) {
      // A run filtered to some files (`pnpm run test:core-notyet <file>`) judges those files only; the full run gets
      // every file the config includes, a file that failed to collect too (its rows then match nothing: "missing").
      if (!leaves.has(file)) continue;
      for (const row of rows) {
        const fullName = caseFullName(row);
        const leaf = leaves.get(file)?.get(matchKey(fullName));
        outcomes.push({ file, fullName, kinds: row.kinds ?? [], state: leaf?.state, errorName: leaf?.errorName, errorMessage: leaf?.errorMessage, routes: leaf?.routes ?? [] });
      }
    }
    const judgements = outcomes.map(judgeNotYet);
    const counts = new Map<string, number>();
    for (const judgement of judgements) counts.set(judgement.verdict, (counts.get(judgement.verdict) ?? 0) + 1);
    const summary = `not-yet route audit: ${judgements.length} cases; ${[...counts].map(([verdict, n]) => `${verdict} ${n}`).join(", ")}`;
    const table = [summary, ...notYetTable(judgements)].join("\n") + "\n";
    if (process.env.NOTYET_TABLE) writeFileSync(process.env.NOTYET_TABLE, table);
    else process.stdout.write(table);
    const failures = notYetFailures(judgements);
    if (failures.length > 0) {
      process.stdout.write(failures.join("\n") + "\n");
      throw new Error(
        `NOTYET1 gate rule: ${failures.length} not-yet case(s) neither decline on the core nor match their own assertions there ` +
          "(see the lines above). A not-yet case must decline (the routing proves it) or be as good as classic on the core.",
      );
    }
  }
}
