import { describe, expect, it } from "vitest";
import { judgeNotYet, notYetFailures, type NotYetOutcome } from "./notyet-rule.js";

/** NOTYET1: the gate rule's judgement, on synthetic outcomes shaped like the audit's (notyet-reporter.ts). */
const base: NotYetOutcome = { file: "f.test.ts", fullName: "latch snaps", kinds: ["bjt_npn"], state: "pass", routes: [] };
const core = { at: "load" as const, engine: "core", reasons: [] };
const declined = { at: "load" as const, engine: "classic", reasons: ["topology:transistor-snap-loop:q1+q2"] };
const leftCore = { at: "run" as const, engine: "classic", reasons: ["solve-failed"] };

describe("not-yet gate rule (NOTYET1)", () => {
  it("passes a case whose every load the core declines, the routing naming the reason", () => {
    const judged = judgeNotYet({ ...base, state: "fail", errorName: "CoreSuiteFellBackError", routes: [declined] });
    expect(judged).toMatchObject({ verdict: "declined", ok: true, route: "declined: topology:transistor-snap-loop:q1+q2" });
    // The audit skips a test at its decline (notyet-setup.ts): judged by its routes, not as a case that did not run.
    expect(judgeNotYet({ ...base, state: "skip", routes: [declined] })).toMatchObject({ verdict: "declined", ok: true });
    expect(judgeNotYet({ ...base, state: "skip", routes: [core, leftCore] })).toMatchObject({ verdict: "core-agrees-then-declined", ok: true });
  });

  it("passes a case that ran on the core and met its own assertions", () => {
    expect(judgeNotYet({ ...base, routes: [core] })).toMatchObject({ verdict: "core-agrees", ok: true, route: "core" });
  });

  it("passes a case whose run left the core (auto replays it on classic)", () => {
    const judged = judgeNotYet({ ...base, state: "fail", errorName: "CoreSuiteFellBackError", routes: [core, leftCore] });
    expect(judged).toMatchObject({ verdict: "core-agrees-then-declined", ok: true });
  });

  it("passes a case that never routed a board through the adapter, and one that did not run", () => {
    expect(judgeNotYet(base)).toMatchObject({ verdict: "no-route", ok: true });
    expect(judgeNotYet({ ...base, state: "skip" })).toMatchObject({ verdict: "not-run", ok: true });
  });

  it("fails, naming the case, one that ran on the core and missed its own assertion (a silent wrong answer)", () => {
    const outcome = { ...base, state: "fail", errorName: "AssertionError", errorMessage: "expected 1.069 to be greater than 4.5", routes: [core] };
    const judged = judgeNotYet(outcome);
    expect(judged).toMatchObject({ verdict: "core-differs", ok: false });
    const lines = notYetFailures([judged]);
    expect(lines).toHaveLength(1);
    expect(lines[0]).toContain('"latch snaps" (f.test.ts)');
    expect(lines[0]).toContain("silent wrong answer");
  });

  it("fails a case that ran on the core and threw something other than a decline, and a row no test matched", () => {
    expect(judgeNotYet({ ...base, state: "fail", errorName: "Error", errorMessage: "solve failed", routes: [core] })).toMatchObject({ verdict: "core-error", ok: false });
    expect(judgeNotYet({ ...base, state: undefined })).toMatchObject({ verdict: "missing", ok: false });
  });
});
