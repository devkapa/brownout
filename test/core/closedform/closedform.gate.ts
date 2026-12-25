/**
 * CFGATE1 gate (`pnpm run test:core-closedform`, release blocker 50): RC and RL tails on the core under
 * `engine: "auto"`, at 1 ms, 1/60 s and whole-run frames, held to their closed forms (cases.ts): each probe's
 * voltage and current to W0, each crossing to its tolerance (cases.ts crossingTol). Today's failures are listed in
 * known.json; a case fails on a finding not listed (NEW) and on a listed one no longer seen (STALE), as the frames
 * gate's known.json does. CORE_CLOSEDFORM_OUT, when set, gets every finding as JSON lines.
 */
import { appendFileSync, readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../../src/core/wasm.js";
import { CLOSED_FORM_CASES } from "./cases.js";
import { judgeCrossing, judgeProbe, type CfFinding } from "./closedform.js";

const FRAMES: readonly (number | null)[] = [1e-3, 1 / 60, null];
const known = new Set((JSON.parse(readFileSync(join(__dirname, "known.json"), "utf8")) as { known: string[] }).known);

beforeAll(async () => {
  await initCore();
});

describe("closed-form tails on the core (CFGATE1)", () => {
  for (const c of CLOSED_FORM_CASES) {
    it(c.id, () => {
      const findings: CfFinding[] = [];
      for (const frameS of FRAMES) {
        for (const probe of c.probes) findings.push(...judgeProbe(c, probe, frameS).findings);
        if (c.crossing) findings.push(...judgeCrossing(c, frameS));
      }
      const out = process.env.CORE_CLOSEDFORM_OUT;
      if (out) for (const f of findings) appendFileSync(out, JSON.stringify({ case: c.id, ...f }) + "\n");
      const seen = new Set(findings.map((f) => f.key));
      const fresh = findings.filter((f) => !known.has(f.key)).map((f) => `NEW ${f.key}: ${f.detail}`);
      const stale = [...known].filter((k) => k.startsWith(`${c.id} @ `) && !seen.has(k)).map((k) => `STALE ${k}`);
      expect([...fresh, ...stale]).toEqual([]);
    });
  }

  it("known.json names only cases that exist", () => {
    const ids = new Set(CLOSED_FORM_CASES.map((c) => c.id));
    expect([...known].filter((k) => !ids.has(k.split(" @ ")[0]!))).toEqual([]);
  });
});
