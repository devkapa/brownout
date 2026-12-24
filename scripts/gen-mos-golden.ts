/**
 * Generates core/src/devices/mosfet_golden.rs (W3-T2): classic's own
 * `mosfetModel` handler (src/sim/engine/devices/semiconductors.ts over
 * elements.ts's `stampMOSFET`) run on a three-node stub context (D = 0,
 * G = 1, S = 2), its gate charge included.
 *
 * Each row stamps once at `x` with a step `h`, the committed gate pair
 * `(vgs, vgd)` in `state.mosfetGates`, and `dcSolveMode` on or off, then
 * reads the reported current (`updateCurrent`, with the same pair as the
 * pre-commit `previousMosfetGate`). Rows with `h = 0` or in DC carry no
 * gate charge, as classic's.
 *
 * The stub has no catalog (`modelParam` returns the instance param or the
 * fallback), so the row's record is what compile/transistors.ts resolves for
 * a part with no `catalogUid` (`cgs`, `cgd` given as instance params).
 *
 * Fields: kind, [vto, k, lambda, cgs, cgd, bodyDiodeVf, i_c_max], t_c,
 * x [vd, vg, vs], h, [vgsPrev, vgdPrev], dc (0/1), the 3x3 matrix (rows and
 * columns D, G, S), the right-hand side, the element current.
 *
 * Run `pnpm exec tsx scripts/gen-mos-golden.ts` from the package root.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
// sim-engine first: it initialises the device registry that semiconductors.ts
// is part of (importing the model module alone trips the registry cycle).
import { junctionForwardVoltage, thermalVoltage } from "../src/sim/engine/sim-engine.js";
import type { DeviceContext } from "../src/sim/engine/device-registry.js";
import { mosfetModel } from "../src/sim/engine/devices/semiconductors.js";

const scriptDir = path.dirname(fileURLToPath(import.meta.url));
const outPath = path.join(scriptDir, "..", "core", "src", "devices", "mosfet_golden.rs");
const KIND_CODE: Record<string, number> = { nmos: 112, pmos: 113 };
const T_VALUES = [-40, 25, 125];
type Params = Record<string, number>;
// The literal defaults, the catalog parts' values, the physics-reference part
// (VTO 1, K 0.01), the ngspice deck's matched model, and a high body Vf.
const PARAM_SETS: readonly Params[] = [
  {},
  { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 5.5e-11, cgd: 5e-12 },
  { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 4e-11, cgd: 2e-11 },
  { vto: 1, k: 0.01 },
  { vto: 1.5, k: 0.05, lambda: 0.01, cgs: 1e-9, cgd: 2e-10, bodyDiodeVf: 0.9 },
];
function recordOf(p: Params): number[] {
  return [p.vto ?? 0.7, p.k ?? 0.02, p.lambda ?? 0, p.cgs ?? 0, p.cgd ?? 0, p.bodyDiodeVf ?? 0.7, 0];
}
// (vD, vG, vS) in NMOS polarity; a PMOS row negates them. Cut-off, the
// physics-reference bias (VGS 5, VDS 2), triode, saturation, the vDS = vOV
// joint, reverse conduction (vDS < 0, vOV > 0 and <= 0), the body diode
// forward at its 1 A anchor and past 40 Vt, and a source off ground.
const POINTS: readonly (readonly [number, number, number])[] = [
  [0, 0, 0],
  [5, 0, 0],
  [2, 5, 0],
  [3, 5, 0],
  [10, 5, 0],
  [4.3, 5, 0],
  [0.1, 2, 0],
  [-3, 5, 0],
  [-0.5, 0.9, 0],
  [-0.7, 0, 0],
  [-1.5, 0, 0],
  [12, 3.4, 1.1],
];
// (h, vgsPrev, vgdPrev, dc).
const STEPS: readonly (readonly [number, number, number, number])[] = [
  [0, 0, 0, 0],
  [1e-6, 0, 0, 0],
  [1e-6, 4.2, -1.3, 0],
  [2.5e-8, 1.1, 3.3, 0],
  [1e-6, 4.2, -1.3, 1],
];

interface Row {
  kind: number;
  record: number[];
  t: number;
  x: number[];
  h: number;
  gate: number[];
  dc: number;
  a: number[];
  b: number[];
  current: number;
}

function run(kind: string, params: Params, t: number, x: number[], h: number, gate: { vgs: number; vgd: number }, dc: boolean) {
  const a = new Array(9).fill(0);
  const b = new Array(3).fill(0);
  let current = Number.NaN;
  const comp = { id: "m1", kind, pins: [{ id: "d" }, { id: "g" }, { id: "s" }], params };
  const ctx = {
    junctionVt: () => thermalVoltage(t),
    junctionVf: (vf: number) => junctionForwardVoltage(vf, t),
    pinNode: (_id: string, pin: string) => (pin === "d" ? 0 : pin === "g" ? 1 : 2),
    vAt: (xs: Float64Array, i: number) => (i < 0 ? 0 : xs[i]!),
    modelParam: (c: { params: Params }, key: string, fallback: number) => c.params[key] ?? fallback,
    dcSolveMode: () => dc,
    state: { mosfetGates: new Map([["m1", gate]]) },
    previousMosfetGate: () => gate,
    mna: {
      size: 3,
      add(row: number, col: number, val: number) {
        a[row * 3 + col] += val;
      },
      addB(row: number, val: number) {
        b[row] += val;
      },
    },
    setElementCurrent: (_id: string, i: number) => {
      current = i;
    },
  } as unknown as DeviceContext;
  const xs = new Float64Array(x);
  mosfetModel.stamp!(ctx, comp as never, xs, h);
  // Classic's readout runs with the step's h; a DC solve's readout has none.
  mosfetModel.updateCurrent!(ctx, comp as never, xs, dc ? 0 : h);
  return { a, b, current };
}

const rows: Row[] = [];
for (const kind of ["nmos", "pmos"]) {
  const pol = kind === "nmos" ? 1 : -1;
  for (const t of T_VALUES) {
    for (const params of PARAM_SETS) {
      const record = recordOf(params);
      for (const p of POINTS) {
        const x = p.map((v) => pol * v);
        for (const [h, vgs, vgd, dc] of STEPS) {
          const gate = { vgs: pol * vgs, vgd: pol * vgd };
          rows.push({ kind: KIND_CODE[kind]!, record, t, x, h, gate: [gate.vgs, gate.vgd], dc, ...run(kind, params, t, x, h, gate, dc === 1) });
        }
      }
    }
  }
}

function fmt(v: number): string {
  if (Number.isNaN(v)) return "f64::NAN";
  const s = v.toExponential(17);
  return s.includes("e") ? s.replace("e+", "e") : s;
}

const lines: string[] = [];
lines.push("// GENERATED by scripts/gen-mos-golden.ts -- do not hand-edit.");
lines.push("// Run `pnpm exec tsx scripts/gen-mos-golden.ts` from the package root to regenerate.");
lines.push("//");
lines.push("// Each row runs classic's own `mosfetModel` handler on a three-node stub (D 0, G 1, S 2).");
lines.push("// Fields: kind, [vto, k, lambda, cgs, cgd, body_vf, i_c_max], t_c, x [vd, vg, vs], h,");
lines.push("// [vgs_prev, vgd_prev], dc (0/1), the matrix (rows, columns D G S), the right-hand side,");
lines.push("// the element current.");
lines.push(`// ${rows.length} rows total.`);
lines.push("#[allow(clippy::type_complexity)]");
lines.push("pub const GOLDEN_ROWS: &[(u32, [f64; 7], f64, [f64; 3], f64, [f64; 2], u8, [f64; 9], [f64; 3], f64)] = &[");
for (const r of rows) {
  const arr = (xs: number[]) => `[${xs.map(fmt).join(", ")}]`;
  lines.push(`    (${r.kind}, ${arr(r.record)}, ${fmt(r.t)}, ${arr(r.x)}, ${fmt(r.h)}, ${arr(r.gate)}, ${r.dc}, ${arr(r.a)}, ${arr(r.b)}, ${fmt(r.current)}),`);
}
lines.push("];");
fs.writeFileSync(outPath, lines.join("\n") + "\n");
console.log(`wrote ${rows.length} rows to ${path.relative(process.cwd(), outPath)}`);
