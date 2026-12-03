// DLY1 probe: the course race, OR -> 74LS157 -> /WE vs 74LS161 -> 28C16 data, in both engines.
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { raceCircuit } from "../../test/helpers/dly1-circuits.js";

const T0 = 1e-6;
await initCore();
const c: SimCircuit = raceCircuit();
const core = new CoreEngine();
core.load(c);
core.advance(T0 - 50e-9);
const seen: Record<string, number> = {};
for (let t = T0 - 50e-9; t < T0 + 400e-9; t += 0.5e-9) {
  core.advance(t);
  for (const k of ["clk/pos", "or/1y", "mux/1y", "cnt/qa", "rom/io0"]) {
    const v = (core.getNetV()[core.getNetIdForPin(k.split("/")[0]!, k.split("/")[1]!)!] ?? 0) > 2.5 ? 1 : 0;
    if (seen[k] === undefined && v === 1) seen[k] = (t - T0) * 1e9;
  }
}
console.log("core first-high ns after clk td:", JSON.stringify(seen));
core.dispose();

const r = new HeadlessRunner({ engine: "classic" });
r.load(c);
const nets = Object.fromEntries(["or/1y", "mux/1y", "cnt/qa", "rom/io0", "clk/pos"].map((k) => [k, r.netIdFor(k.split("/")[0]!, k.split("/")[1]!)!]));
const cs: Record<string, number> = {};
r.run({ durationS: T0 + 2e-6, onSample: (s) => {
  for (const [k, n] of Object.entries(nets)) if (cs[k] === undefined && s.simTime > T0 - 1e-7 && (s.netV[n] ?? 0) > 2.5) cs[k] = (s.simTime - T0) * 1e9;
} });
console.log("classic first-high ns:", JSON.stringify(cs));
