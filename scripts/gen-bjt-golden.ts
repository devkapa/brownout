/**
 * Generates core/src/devices/bjt_golden.rs (W3-T1): classic's own `bjtModel`
 * handler (src/sim/engine/devices/semiconductors.ts over elements.ts's
 * `bjtLinearization`) run on a three-node stub context (C = 0, B = 1, E = 2).
 *
 * Two row shapes:
 * - a cold stamp (no previous junction pair, so `pnjlim` is inert) and the
 *   committed element current at `x`: I_C, I_B, I_E and the Jacobian from
 *   the stamp's matrix and right-hand side;
 * - a stamp after one at `xOld` (the previous limited pair stored), where
 *   `pnjlim` acts: the limited linearisation, and whether it limited.
 *
 * The stub has no catalog (`modelParam` returns the instance param or the
 * fallback), so the row's record is what compile/transistors.ts resolves for
 * a part with no `catalogUid`. Classic's BJT carries no charge: the Rust
 * replay also asserts every `q` and `c` is zero.
 *
 * Each row: kind code, the six `bjt_param` values, t_c, the old iterate
 * (NaN for a cold stamp), the iterate, the 3x3 matrix (rows and columns
 * C, B, E), the right-hand side, the element current (NaN for a warm stamp)
 * and the limited flag.
 *
 * Run `pnpm exec tsx scripts/gen-bjt-golden.ts` from the package root.
 */

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

// sim-engine first: it initialises the device registry that semiconductors.ts
// is part of (importing the model module alone trips the registry cycle).
import { thermalVoltage } from "../src/sim/engine/sim-engine.js";
import type { DeviceContext } from "../src/sim/engine/device-registry.js";
import { bjtModel } from "../src/sim/engine/devices/semiconductors.js";

const scriptDir = path.dirname(fileURLToPath(import.meta.url));
const outPath = path.join(scriptDir, "..", "core", "src", "devices", "bjt_golden.rs");

const KIND_CODE: Record<string, number> = { bjt_npn: 110, bjt_pnp: 111 };
const T_VALUES = [-40, 25, 125];

type Params = Record<string, number>;

// Every literal default, the catalog parts (Is 1e-14, VA 75 / 100), the
// physics-reference part, the ngspice deck's matched model, unequal emission
// coefficients and betas, and an Early voltage of 0 (none).
const PARAM_SETS: readonly Params[] = [
  {},
  { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 },
  { Is: 1e-14, earlyVoltage: 100 },
  { Is: 1e-16, betaF: 100 },
  { Is: 1e-14, betaF: 200, betaR: 4, earlyVoltage: 74 },
  { Is: 5e-15, betaF: 50, betaR: 0.5, nF: 1.2, nR: 1.5, earlyVoltage: 20 },
  { Is: 1e-14, earlyVoltage: 0 },
];

/** What compile/transistors.ts resolves for a part with no catalogUid. */
function recordOf(p: Params): number[] {
  return [p.Is ?? 1e-16, p.betaF ?? 100, p.betaR ?? 1, p.nF ?? 1, p.nR ?? 1, p.earlyVoltage ?? 0];
}

// (vC, vB, vE) in NPN polarity; a PNP row negates them. Cut-off, the
// physics-reference bias, forward-active at several Vbe including the clamp
// (1.2 V past 40 nF Vt) and beyond, saturation, reverse-active, and Vce past
// -VA (the Early floor).
const POINTS: readonly (readonly [number, number, number])[] = [
  [0, 0, 0],
  [5, 0, 0],
  [5, 0.7, 0],
  [5, 0.65, 0],
  [2, 0.72, 0.1],
  [5, 1.2, 0],
  [3, 2.5, 0],
  [0.05, 0.75, 0],
  [0, 0.7, 5],
  [-0.2, 0.6, 0.4],
  [-120, 0.7, 0],
  [12, 3.4, 2.7],
];

// (old, new) pairs where pnjlim engages on one junction or both.
const LIMIT_PAIRS: readonly [readonly [number, number, number], readonly [number, number, number]][] = [
  [[5, 0.6, 0], [5, 1.5, 0]],
  [[5, 0, 0], [5, 2, 0]],
  [[0, 0.65, 0], [-3, 1.8, 0.2]],
  [[5, 0.7, 0], [5, 0.72, 0]],
  [[1, 0.8, 0], [0.1, 0.95, 0]],
  [[0.2, 0.7, 0], [0.2, 0.7, -0.9]],
];

interface Row {
  kind: number;
  record: number[];
  t: number;
  old: number[];
  x: number[];
  a: number[];
  b: number[];
  current: number;
  limited: number;
}

function run(kind: string, params: Params, t: number, x: number[], old: number[] | null): Omit<Row, "kind" | "record" | "t" | "old" | "x"> {
  const a = new Array(9).fill(0);
  const b = new Array(3).fill(0);
  let current = Number.NaN;
  let limited = 0;
  let prev: { vBE: number; vBC: number } | undefined;
  const comp = { id: "q1", kind, pins: [{ id: "c" }, { id: "b" }, { id: "e" }], params };
  const ctx = {
    junctionVt: () => thermalVoltage(t),
    isOpenPin: () => false,
    pinNode: (_id: string, pin: string) => (pin === "c" ? 0 : pin === "b" ? 1 : 2),
    vAt: (xs: Float64Array, i: number) => (i < 0 ? 0 : xs[i]!),
    modelParam: (c: { params: Params }, key: string, fallback: number) => c.params[key] ?? fallback,
    ambientTempC: () => t,
    bjtJunctionCache: () => undefined,
    bjtPrevJunction: () => prev,
    setBjtPrevJunction: (_id: string, p: { vBE: number; vBC: number }) => {
      prev = p;
    },
    markJunctionLimitedThisIteration: () => {
      limited = 1;
    },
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
  if (old) {
    bjtModel.stamp!(ctx, comp as never, new Float64Array(old), 1e-6);
    a.fill(0);
    b.fill(0);
    limited = 0;
  }
  const xs = new Float64Array(x);
  bjtModel.stamp!(ctx, comp as never, xs, 1e-6);
  if (!old) bjtModel.updateCurrent!(ctx, comp as never, xs, 1e-6);
  return { a, b, current, limited };
}

const rows: Row[] = [];
for (const kind of ["bjt_npn", "bjt_pnp"]) {
  const pol = kind === "bjt_npn" ? 1 : -1;
  for (const t of T_VALUES) {
    for (const params of PARAM_SETS) {
      const record = recordOf(params);
      for (const p of POINTS) {
        const x = p.map((v) => pol * v);
        rows.push({ kind: KIND_CODE[kind]!, record, t, old: [NaN, NaN, NaN], x, ...run(kind, params, t, x, null) });
      }
      for (const [o, n] of LIMIT_PAIRS) {
        const old = o.map((v) => pol * v);
        const x = n.map((v) => pol * v);
        rows.push({ kind: KIND_CODE[kind]!, record, t, old, x, ...run(kind, params, t, x, old) });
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
lines.push("// GENERATED by scripts/gen-bjt-golden.ts -- do not hand-edit.");
lines.push("// Run `pnpm exec tsx scripts/gen-bjt-golden.ts` from the package root to regenerate.");
lines.push("//");
lines.push("// Each row runs classic's own `bjtModel` handler on a three-node stub (C 0, B 1, E 2).");
lines.push("// Fields: kind, [is, beta_f, beta_r, n_f, n_r, early], t_c, old [vc, vb, ve] (NaN: a cold");
lines.push("// stamp), x [vc, vb, ve], the matrix (rows, columns C B E), the right-hand side,");
lines.push("// the element current (NaN on a warm row), limited (0/1).");
lines.push(`// ${rows.length} rows total.`);
lines.push("#[allow(clippy::type_complexity)]");
lines.push("pub const GOLDEN_ROWS: &[(u32, [f64; 6], f64, [f64; 3], [f64; 3], [f64; 9], [f64; 3], f64, u8)] = &[");
for (const r of rows) {
  const arr = (xs: number[]) => `[${xs.map(fmt).join(", ")}]`;
  lines.push(`    (${r.kind}, ${arr(r.record)}, ${fmt(r.t)}, ${arr(r.old)}, ${arr(r.x)}, ${arr(r.a)}, ${arr(r.b)}, ${fmt(r.current)}, ${r.limited}),`);
}
lines.push("];");
fs.writeFileSync(outPath, lines.join("\n") + "\n");
console.log(`wrote ${rows.length} rows to ${path.relative(process.cwd(), outPath)}`);
