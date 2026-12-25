/**
 * CFGATE1 point 2: the closed-form tails (test/core/closedform/cases.ts) on classic and on the core under auto, at
 * 1/60 s frames (the app's) and 1 ms. Per case and engine: over readings at 0.1, 0.5, 1, 2, 3, 4 and 5 tau after the
 * edge (each the end of a run's last frame), the largest |v - v_cf| as a share of the tail's largest |v_cf| (V0 for
 * a decay, the swing for a charge), the same for the current, and the crossing error (absolute and as a share of
 * tau) where the case has one: the core's trace edge, classic's first step past half the supply.
 *
 *   pnpm exec tsx scripts/core-closedform-classic.ts
 */
import { createRequire } from "node:module";
import { initCore } from "../src/core/wasm.js";
import { setAvr8Module } from "../src/sim/engine/mcu.js";
import { CLOSED_FORM_CASES } from "../test/core/closedform/cases.js";
import { frameLabel, runCase, type EngineName } from "../test/core/closedform/closedform.js";

await initCore();
setAvr8Module(createRequire(import.meta.url)("avr8js"));

const pct = (x: number) => (Number.isFinite(x) ? `${(x * 100).toPrecision(3)} %` : "n/a");
const rows: string[] = ["| case | frames | engine (route) | max dV / V0 | max dI / I0 | crossing dt | dt / tau |", "|---|---|---|---|---|---|---|"];
for (const c of CLOSED_FORM_CASES) {
  for (const frameS of [1 / 60, 1e-3]) {
    for (const engine of ["auto", "classic"] as EngineName[]) {
      const [t0, t1] = c.tail;
      let vScale = 0, iScale = 0, dv = 0, di = 0, route = "";
      for (let k = 0; k <= 200; k++) {
        const ref = c.at(t0 + ((t1 - t0) * k) / 200);
        for (const x of Object.values(ref.v)) vScale = Math.max(vScale, Math.abs(x));
        for (const x of Object.values(ref.i)) iScale = Math.max(iScale, Math.abs(x));
      }
      // The host-visible readings: a run whose last frame ends at each tail probe (k tau after the edge, k = 0.1, 0.5,
      // 1, 2, 3, 4, 5), read the same way on both engines.
      for (const k of [0.1, 0.5, 1, 2, 3, 4, 5]) {
        const t = t0 + k * c.tau;
        const p = runCase(c, engine, frameS, t);
        route = p.route.split(" (")[0]!;
        const ref = c.at(t);
        for (const [key, x] of Object.entries(ref.v)) dv = Math.max(dv, Math.abs(p.netV[key]! - x));
        for (const [key, x] of Object.entries(ref.i)) di = Math.max(di, Math.abs(p.elementI[key]! - x));
      }
      const r = runCase(c, engine, frameS, t1, true);
      let cross = "n/a", crossTau = "n/a";
      if (c.crossing) {
        const x = c.crossing;
        const net = r.nets[x.outNet.join(".")]!;
        // Core: its trace's edge (the core reports samples per run, not per step). Classic: the first step past half
        // the supply, so classic's figure carries up to one step of lateness the core's does not.
        const edge = r.edges.find((e) => e.key === x.slot && e.value === x.to && e.t > (c.flip?.t ?? 0));
        const hit = edge ? { simTime: edge.t } : r.samples.find((s) => s.simTime > (c.flip?.t ?? 0) && (x.to ? s.netV[net]! > 2.5 : s.netV[net]! < 2.5));
        if (hit) {
          const dt = hit.simTime - x.t;
          cross = `${dt.toExponential(2)} s`;
          crossTau = pct(Math.abs(dt) / c.tau);
        } else cross = "none";
      }
      rows.push(`| ${c.id} | ${frameLabel(frameS)} | ${engine === "auto" ? "core" : "classic"} (${route}) | ${pct(dv / vScale)} | ${pct(di / iScale)} | ${cross} | ${crossTau} |`);
    }
  }
}
process.stdout.write(rows.join("\n") + "\n");
