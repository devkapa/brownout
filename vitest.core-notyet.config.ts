/**
 * NOTYET1: the not-yet route audit and its gate rule (test/core/suites/notyet-rule.ts).
 *
 * Collects every test file with a "not-yet" row in classification.json (`suites` and `unwired`), selects exactly those
 * rows' full names, and runs them through the core-suites engine alias (vitest.core-suites.config.ts's
 * `engineAliasPlugin`) with the adapter's route audit on (notyet-setup.ts): every runner is `engine: "auto"` over
 * HeadlessRunner's default kinds, as the app routes a board. NotYetReporter writes the audit table and fails the run
 * naming any not-yet case that ran on the core and did not meet its own assertions. `pnpm run test:core-notyet`.
 */
import { defineConfig } from "vitest/config";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { engineAliasPlugin } from "./vitest.core-suites.config.js";
import { caseFullName } from "./test/core/suites/gate-reporter.js";
import { NotYetReporter, matchKey, notYetRows } from "./test/core/suites/notyet-reporter.js";

const ROOT = path.dirname(fileURLToPath(import.meta.url));
const ROWS = notYetRows(ROOT);
const FILES = [...ROWS.keys()];
const NAMES = [...new Set([...ROWS.values()].flat().map((row) => matchKey(caseFullName(row))))];

function escapeRegExp(value: string): string {
  return value.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");
}

export default defineConfig({
  plugins: [engineAliasPlugin(FILES)],
  test: {
    include: FILES,
    // Rows and titles meet on notyet-reporter.ts `matchKey` (">" dropped): a gap may hold a ">" on the test's side.
    testNamePattern: new RegExp(`^(?:${NAMES.map((key) => key.split(" ").map(escapeRegExp).join("[\\s>]+")).join("|")})$`),
    environment: "node",
    globalSetup: ["test/setup/build-core.ts", "test/setup/build-core-full-test.ts"],
    setupFiles: [
      "test/core/suites/setup.ts",
      "test/core/suites/notyet-setup.ts",
      "test/setup/register-mcu-modules.ts",
      "test/setup/yield-between-tests.ts",
    ],
    reporters: ["default", new NotYetReporter(ROOT)],
  },
});
