/**
 * Generates core/src/devices/diode_golden.rs (W3-D1): classic's own
 * `diodeModel` handler (src/sim/engine/devices/semiconductors.ts, the shared
 * `stampShockleyJunction` / `commitShockleyJunctionCurrent` bodies with
 * `isLed` false) run on a two-node stub context, one row per
 * (kind, params, ambient, v).
 *
 * Where led_golden.rs replays classic's junction-law FUNCTIONS, this replays
 * the diode HANDLER: the diode literals (vf 0.7, n = N_DIODE = 1,
 * iRated 0.1), the `Is` override, the ambient (never a held temperature) and
 * `burnt`. The stub has no catalog (`electricalSpecs` is undefined), so the
 * row's record is what compile/diodes.ts resolves for a part with no
 * specs; the specs reads are compile-diodes.test.ts's.
 *
 * Each row: kind code, the six `led_param` record values, t_c, v, then the
 * stamp's (0,0) matrix entry `g`, its `ieq` (minus b[0]) and the committed
 * element current at `x = [v, 0]`.
 *
 * Run `pnpm exec tsx scripts/gen-diode-golden.ts` from the package root.
 */

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

// sim-engine first: it initialises the device registry that semiconductors.ts
// is part of (importing the model module alone trips the registry cycle).
import "../src/sim/engine/sim-engine.js";
import type { DeviceContext } from "../src/sim/engine/device-registry.js";
import { diodeModel } from "../src/sim/engine/devices/semiconductors.js";

const scriptDir = path.dirname(fileURLToPath(import.meta.url));
const outPath = path.join(scriptDir, "..", "core", "src", "devices", "diode_golden.rs");

const KIND_CODE: Record<string, number> = { diode: 35, schottky_diode: 36 };

// -300 exercises the max(1, T + 273.15) floor; the rest span the physics
// reference's -40..125 C.
const T_VALUES = [-300, -40, 25, 85, 125];

type Params = Record<string, number>;

// Each set is one way a part reaches the handler: every literal default,
// the catalog values, the physics-reference parts, the ngspice rectifier's
// SPICE model (Is and n), a vf past 80 VtN (vSat clips below vf), the
// 0.05 V floor, a large iRated and a burnt part.
const PARAM_SETS: readonly Params[] = [
  {},
  { vf: 0.3 },
  { vf: 0.7, iRated: 1 },
  { vf: 0.3, iRated: 1 },
  { vf: 0.7, iRated: 0.01, n: 1 },
  { vf: 0.7, iRated: 0.1, n: 1 },
  { Is: 2.52e-9, n: 1.752 },
  { Is: 1e-14 },
  { Is: 1e-40, n: 0.05 },
  { vf: 3.0, n: 1 },
  { vf: 0.05, iRated: 0.02 },
  { vf: 0.7, iRated: 1000, n: 2 },
  { vf: 0.7, burnt: 1 },
];

interface Row {
  kind: number;
  record: number[];
  t: number;
  v: number;
  g: number;
  ieq: number;
  current: number;
}

/** What compile/diodes.ts resolves for a part with no catalog specs. */
function recordOf(p: Params): number[] {
  const isSet = p.Is !== undefined ? 1 : 0;
  return [p.vf ?? 0.7, p.n ?? 1, p.iRated ?? 0.1, isSet, isSet ? p.Is! : 0, p.burnt ? 1 : 0];
}

function run(kind: string, params: Params, t: number, v: number): { g: number; ieq: number; current: number } {
  let g = 0;
  let negIeq = 0;
  let current = Number.NaN;
  const x = new Float64Array([v, 0]);
  const comp = { id: "d1", kind, pins: [{ id: "a" }, { id: "k" }], params };
  const ctx = {
    pinNode: (_id: string, pin: string) => (pin === "a" ? 0 : 1),
    vAt: (xs: Float64Array, i: number) => (i < 0 ? 0 : xs[i]!),
    hasFailure: () => false,
    electricalSpecs: () => undefined,
    ambientTempC: () => t,
    state: { thermalDevices: new Map() },
    mna: {
      size: 2,
      add(row: number, col: number, val: number) {
        if (row === 0 && col === 0) g += val;
      },
      addB(row: number, val: number) {
        if (row === 0) negIeq += val;
      },
    },
    setElementCurrent: (_id: string, i: number) => {
      current = i;
    },
  } as unknown as DeviceContext;
  diodeModel.stamp!(ctx, comp as never, x, 1e-6);
  diodeModel.updateCurrent!(ctx, comp as never, x, 1e-6);
  return { g, ieq: -negIeq, current };
}

function vSatOf(record: number[], t: number): number {
  const vt = 8.617333262145e-5 * Math.max(1, t + 273.15);
  const vf = Math.max(0.05, record[0]! - 0.002 * (t - 25));
  const vtn = record[1]! * vt;
  return Math.min(Math.max(40 * vtn, vf + 5 * vtn), 80 * vtn);
}

const rows: Row[] = [];
for (const kind of ["diode", "schottky_diode"]) {
  for (const t of T_VALUES) {
    for (const params of PARAM_SETS) {
      const record = recordOf(params);
      const vsat = vSatOf(record, t);
      for (const v of [-5, -1.23, 0, 0.3, 0.6, vsat * 0.99, vsat, vsat + 0.5]) {
        const { g, ieq, current } = run(kind, params, t, v);
        rows.push({ kind: KIND_CODE[kind]!, record, t, v, g, ieq, current });
      }
    }
  }
}

function fmt(v: number): string {
  if (Number.isNaN(v)) return "f64::NAN";
  if (v === Number.POSITIVE_INFINITY) return "f64::INFINITY";
  if (v === Number.NEGATIVE_INFINITY) return "f64::NEG_INFINITY";
  const s = v.toExponential(17);
  return s.includes("e") ? s.replace("e+", "e") : s;
}

const lines: string[] = [];
lines.push("// GENERATED by scripts/gen-diode-golden.ts -- do not hand-edit.");
lines.push("// Run `pnpm exec tsx scripts/gen-diode-golden.ts` from the package root to regenerate.");
lines.push("//");
lines.push("// Each row runs classic's own `diodeModel` handler (stamp, then commit) at one");
lines.push("// (kind, params, ambient, v) point on a two-node stub context.");
lines.push("// Fields: kind, vf, n, i_rated, is_set, is, burnt, t_c, v, g, ieq, current.");
lines.push(`// ${rows.length} rows total.`);
lines.push("#[allow(clippy::type_complexity)]");
lines.push("pub const GOLDEN_ROWS: &[(u32, f64, f64, f64, f64, f64, f64, f64, f64, f64, f64, f64)] = &[");
for (const r of rows) {
  const fields = [String(r.kind), ...r.record.map(fmt), fmt(r.t), fmt(r.v), fmt(r.g), fmt(r.ieq), fmt(r.current)];
  lines.push(`    (${fields.join(", ")}),`);
}
lines.push("];");
fs.writeFileSync(outPath, lines.join("\n") + "\n");
console.log(`wrote ${rows.length} rows to ${path.relative(process.cwd(), outPath)}`);
