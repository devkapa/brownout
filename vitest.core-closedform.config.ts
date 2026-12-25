/**
 * CFGATE1 (release blocker 50): the closed-form gate, test/core/closedform/closedform.gate.ts, alone. Its file name
 * keeps it out of `pnpm test` (vitest.config.ts includes *.test.ts): the gate re-runs each case once per probe and
 * frame size.
 */
import { defineConfig } from "vitest/config";

export default defineConfig({
  test: {
    include: ["test/core/closedform/*.gate.ts"],
    environment: "node",
    globalSetup: ["test/setup/build-core.ts"],
    setupFiles: ["test/setup/register-mcu-modules.ts", "test/setup/yield-between-tests.ts"],
    testTimeout: 600_000,
  },
});
