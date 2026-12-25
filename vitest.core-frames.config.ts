/**
 * FRAME1 (release blocker 27): the core-suites cases (CORE_FRAMES_SET=suites, the portable cases of
 * vitest.core-suites.config.ts) or the not-yet cases (CORE_FRAMES_SET=notyet, vitest.core-notyet.config.ts, route
 * audit on), each as its own config runs it, plus test/core/frames/suite-frames-setup.ts, which re-runs the circuit
 * each case gave the core at 1 ms, 20 ms and whole-run frames and writes what differs to CORE_FRAMES_OUT. The cases'
 * own verdicts are not this run's: scripts/core-frames-suites.ts runs both sets and judges the frames alone.
 */
import { defineConfig, type UserConfig } from "vitest/config";
import notyet from "./vitest.core-notyet.config.js";
import suites from "./vitest.core-suites.config.js";

const base = (process.env.CORE_FRAMES_SET === "notyet" ? notyet : suites) as UserConfig;

export default defineConfig({
  plugins: base.plugins,
  test: {
    ...base.test,
    setupFiles: [...((base.test?.setupFiles as string[] | undefined) ?? []), "test/core/frames/suite-frames-setup.ts"],
    reporters: ["dot"],
  },
});
