/**
 * NOTYET1's gate rule: no "not-yet" case may run on the core with a wrong answer.
 *
 * classification.json's "not-yet" rows are kept OUT of gate 1 (vitest.core-suites.config.ts selects portable cases
 * only), but "not-yet" says nothing about where the app routes the board: FLOATQ1's transistor boards were not-yet
 * while `engine: "auto"` ran them on the core with a wrong answer, and nothing went red. vitest.core-notyet.config.ts
 * runs every not-yet case with the adapter's route audit on (adapter.ts `setCoreSuiteRouteAudit`: every runner is
 * `engine: "auto"` over HeadlessRunner's own default kinds, as the app's), and this rule judges each case from its
 * routes and its result. A case passes the rule when:
 *   - it declines: no load ran on the core, or a run left the core (auto replays it on classic); the routing proves
 *     the decline. A load the core declines throws CoreSuiteFellBackError in the adapter, so the case stops there; or
 *   - it ran on the core and met its own assertions, the same assertions classic meets in `pnpm test`: as good as
 *     classic within the case's own tolerance; or
 *   - it never routed a board through the adapter or the host stand-in (its engine is chosen under src/, or it builds
 *     no circuit): nothing of it runs on the core here.
 * Anything else fails the rule, naming the case: it ran on the core and missed an assertion (a silent wrong answer
 * under auto), it ran on the core and threw something other than a decline, or the row matched no test.
 */

/** One route as the adapter records it (adapter.ts CoreSuiteRoute). */
export interface NotYetRoute {
  at: "load" | "run";
  engine: string;
  reasons: string[];
}

/** One not-yet case's outcome under the audit. */
export interface NotYetOutcome {
  file: string;
  fullName: string;
  kinds: readonly string[];
  /** vitest's state ("pass", "fail", "skip", "todo"), or undefined when no test matched the row. */
  state: string | undefined;
  /** The first error's name and message, when the case failed. */
  errorName?: string;
  errorMessage?: string;
  routes: readonly NotYetRoute[];
}

export type NotYetVerdict =
  | "declined"
  | "core-agrees"
  | "core-agrees-then-declined"
  | "no-route"
  | "not-run"
  | "core-differs"
  | "core-error"
  | "missing";

export interface NotYetJudgement {
  outcome: NotYetOutcome;
  verdict: NotYetVerdict;
  /** "core" or "declined: <reasons>" or "-". */
  route: string;
  ok: boolean;
}

const FELL_BACK = "CoreSuiteFellBackError";

function declineReasons(routes: readonly NotYetRoute[]): string[] {
  return [...new Set(routes.filter((route) => route.engine !== "core").flatMap((route) => route.reasons))];
}

/** Judges one not-yet case (see the header comment for the rule). */
export function judgeNotYet(outcome: NotYetOutcome): NotYetJudgement {
  const { routes } = outcome;
  let state = outcome.state;
  const coreLoads = routes.filter((route) => route.at === "load" && route.engine === "core").length;
  const declines = routes.filter((route) => route.engine !== "core");
  const reasons = declineReasons(routes);
  const declinedRoute = `declined: ${reasons.length > 0 ? reasons.join(", ") : "<no reason>"}`;
  const judged = (verdict: NotYetVerdict, route: string, ok: boolean): NotYetJudgement => ({ outcome, verdict, route, ok });

  if (state === undefined) return judged("missing", "-", false);
  // A decline inside a test skips it (notyet-setup.ts), so a skipped case with routes is judged by its routes.
  if (state === "skip" && routes.length > 0) state = coreLoads === 0 ? "fail" : "pass";
  if (state === "skip" || state === "todo") return judged("not-run", "-", true);
  if (routes.length === 0) {
    // A load that declined and threw before it was recorded cannot happen (the adapter records first), so an empty
    // log means the case built its engine elsewhere. A fall-back error with no route is still a decline.
    if (state === "fail" && outcome.errorName === FELL_BACK) return judged("declined", declinedRoute, true);
    return judged("no-route", "-", true);
  }
  if (coreLoads === 0) return judged("declined", declinedRoute, true);
  if (state === "pass") {
    return declines.length === 0 ? judged("core-agrees", "core", true) : judged("core-agrees-then-declined", `core, then ${declinedRoute}`, true);
  }
  // Failed after at least one load on the core.
  if (outcome.errorName === FELL_BACK) return judged("core-agrees-then-declined", `core, then ${declinedRoute}`, true);
  const assertion = outcome.errorName === "AssertionError" || /^expected /.test(outcome.errorMessage ?? "");
  return judged(assertion ? "core-differs" : "core-error", declines.length === 0 ? "core" : `core, then ${declinedRoute}`, false);
}

function oneLine(text: string | undefined, max: number): string {
  return (text ?? "").replace(/\s+/g, " ").trim().slice(0, max);
}

/** The audit table, one row per case: file, case, kinds, route, verdict (and the error, for a failure). */
export function notYetTable(judgements: readonly NotYetJudgement[]): string[] {
  const lines = ["file | case | kinds | route | verdict"];
  for (const { outcome, route, verdict, ok } of judgements) {
    const error = ok ? "" : ` | ${oneLine(`${outcome.errorName ?? ""}: ${outcome.errorMessage ?? ""}`, 400)}`;
    lines.push(`${outcome.file} | ${outcome.fullName} | ${outcome.kinds.join(",")} | ${route} | ${verdict}${error}`);
  }
  return lines;
}

/** The gate's failure lines, one per case the rule refuses; empty when every not-yet case passes it. */
export function notYetFailures(judgements: readonly NotYetJudgement[]): string[] {
  return judgements
    .filter((judgement) => !judgement.ok)
    .map(({ outcome, verdict }) => {
      const what =
        verdict === "missing"
          ? "matched no test that ran"
          : verdict === "core-differs"
            ? "ran on the core under auto and missed its own assertion (a silent wrong answer)"
            : "ran on the core under auto and threw something other than a decline";
      return `  NOT-YET ${verdict.toUpperCase()}: "${outcome.fullName}" (${outcome.file}) ${what}: ${oneLine(outcome.errorMessage, 240)}`;
    });
}
