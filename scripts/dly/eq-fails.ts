/** DLY2 probe: runs the equivalence harness (synthetic + skeleton fixtures) and prints every failing entry's mismatches. */
import { initCore } from "../../src/core/wasm.js";
import { runEquivalenceHarness } from "../../test/core/equivalence/harness.js";

await initCore();
const run = runEquivalenceHarness({ includeBrownoutFixtures: false });
const all = [...run.syntheticOutcomes.map((o) => o.result), ...run.skeletonOutcomes.map((o) => o.result)];
for (const r of all) {
  if (r.status !== "fail") continue;
  console.log(`FAIL ${(r as { entryId?: string; id?: string }).entryId ?? JSON.stringify(r).slice(0, 80)} total ${r.totalMismatches}`);
  for (const m of r.mismatches) console.log("  " + JSON.stringify(m).slice(0, 400));
}
