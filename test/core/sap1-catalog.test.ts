/**
 * The breadboard computer as the app sends it, every part with its catalog uid: the uid gives each capacitor 1 ohm of ESR,
 * which the generator's own board does not have and which once stopped the load ("delta-cycle livelock at t = 0", the clock's
 * 555 at power-on). It loads and its clock runs, on the ideal supply and on a battery.
 *
 * The board is the perf tools' (scripts/perf/boards.ts), kept outside the repo: skipped when it is not on this machine
 * (BROWNOUT_SAP1_BOARDS, or their default directory). ne555-control-pin.test.ts holds its four 555s without it.
 */
import fs from "node:fs";
import path from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { defaultBoardsDir, loadSap1, withAppCatalogUids, withProgramInRam } from "../../scripts/perf/boards.js";

const DIR = process.env.BROWNOUT_SAP1_BOARDS ?? defaultBoardsDir();
const file = ["sap1-max-ideal-running-catalog.sim.json", "sap1-max-ideal-running.sim.json"].map((name) => path.join(DIR, name)).find((f) => fs.existsSync(f));
if (!file) console.warn(`sap1-catalog: SKIPPED. No SAP-1 board in ${DIR}.`);

beforeAll(async () => {
  await initCore();
});

describe.skipIf(!file)("the breadboard computer with the app's catalog uids", () => {
  it.each(["voltage_source", "battery_pack"])("loads and runs its clock on a %s", (kind) => {
    const board = withAppCatalogUids(withProgramInRam(loadSap1(file!)));
    const supply = board.components.find((c) => c.id === "PSU1")!;
    Object.assign(supply, { kind, params: { voltage: 5 } });
    const e = new CoreEngine();
    e.load(board);
    e.enableTrace(true);
    for (let k = 1; k <= 12; k++) e.advance(k / 60);
    expect(e.lastAdvanceFailure ?? null).toBeNull();
    expect(e.lastConverged).toBe(true);
    // 2 kohm (1 ohm of ESR beside it) on 1 uF: set for 2.196 ms from power-on, then 2.10 ms a period.
    const clock = e.readTrace().filter((x) => x.key === "U1" && x.t > 0);
    expect(clock[0]!.value).toBe(0);
    expect(Math.abs(clock[0]!.t - 2.196e-3)).toBeLessThan(5e-6);
    expect(Math.abs(clock.filter((x) => x.value === 1).length - 0.198 / 2.0989e-3)).toBeLessThan(2);
    e.dispose();
  }, 60_000);
});
