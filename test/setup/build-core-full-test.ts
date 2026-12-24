/**
 * W6-A1: builds the test-only `full-test` module (src/core/brownout-core.
 * full-test.wasm, `node scripts/build-core.mjs --full-test`) that the
 * linear-backend suites run on (test/core/suites/linear/). Its own cargo
 * profile and artifact: the shipped module is untouched. Never shipped.
 */
import { spawnSync } from "node:child_process";
import path from "node:path";
import { fileURLToPath } from "node:url";

export default function setup(): void {
  const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");
  const result = spawnSync(process.execPath, [path.join(repoRoot, "scripts", "build-core.mjs"), "--full-test"], {
    cwd: repoRoot,
    stdio: "inherit",
  });
  if (result.error) throw new Error(`failed to run scripts/build-core.mjs --full-test: ${result.error.message}`);
  if (result.status !== 0) throw new Error("scripts/build-core.mjs --full-test failed (see output above).");
}
