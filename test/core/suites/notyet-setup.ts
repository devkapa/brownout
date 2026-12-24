/**
 * NOTYET1: turns the adapter's route audit on for vitest.core-notyet.config.ts and hands each test's routes to the
 * reporter through `task.meta.coreRoutes`. Loads outside a test (a `beforeAll`) are kept and credited to every later
 * test of the file, so a decline or a core run there is never lost.
 */
import { afterEach, beforeEach } from "vitest";
import { setCoreSuiteRouteAudit, type CoreSuiteRoute } from "./adapter.js";

const outside: CoreSuiteRoute[] = [];
let current: CoreSuiteRoute[] = outside;
setCoreSuiteRouteAudit(outside);

beforeEach((context) => {
  current = [];
  // A decline inside a test skips it (vitest's context.skip()), with its routes kept for the rule.
  setCoreSuiteRouteAudit(current, () => {
    (context.task.meta as Record<string, unknown>).coreRoutes = [...outside, ...current];
    context.skip();
  });
});

afterEach((context) => {
  (context.task.meta as Record<string, unknown>).coreRoutes = [...outside, ...current];
  current = outside;
  setCoreSuiteRouteAudit(outside);
});
