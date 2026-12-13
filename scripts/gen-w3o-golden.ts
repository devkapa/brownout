/**
 * W3-O goldens: classic's op-amp handlers (`dualOpAmpModel`, `lm386Model`,
 * src/sim/engine/devices/amps-regulators.ts 759-1174) at classic's
 * operating-point setting (h = 1e-12, fresh state: no pole, no slew), on a
 * stub context. Pins "1".."8" are nodes 0..7, the branch rows 8 and 9.
 *
 * For each pin-voltage vector the branch currents are solved from classic's
 * own branch rows (stamp, read row k for x_k, re-stamp until the active set
 * and x stop moving; the committed `i` is the last x, so the return rail is
 * the steady state's). The golden is the current classic's stamp draws INTO
 * the device at each pin, `A[r] . xs - b[r]`, plus the branch currents.
 * `icPowerInfo` restates the engine's window (sim-engine.ts 6960-7016).
 *
 * Run `pnpm exec tsx scripts/gen-w3o-golden.ts` from the package root.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import "../src/sim/engine/sim-engine.js";
import type { DeviceContext } from "../src/sim/engine/device-registry.js";
import { dualOpAmpModel, lm386Model } from "../src/sim/engine/devices/amps-regulators.js";

const scriptDir = path.dirname(fileURLToPath(import.meta.url));
const outPath = path.join(scriptDir, "../core/src/devices/w3o_golden.rs");

function fmt(v: number): string {
  if (Number.isNaN(v)) return "f64::NAN";
  if (Object.is(v, -0)) return "0.0";
  const s = v.toPrecision(17);
  return s.includes(".") || s.includes("e") ? s : `${s}.0`;
}

// Catalog vcc_range and quiescent_current_a (src/parts/default-parts.json).
const SPECS: Record<string, { min: number; max: number }> = {
  lm358: { min: 3, max: 32 },
  mcp6002: { min: 1.8, max: 6 },
  lm386: { min: 4, max: 12 },
};

function classic(kind: string, gain: number, v: number[]): { cur: number[]; x: number[] } {
  const model = kind === "lm386" ? lm386Model : dualOpAmpModel;
  const vccPin = kind === "lm386" ? 6 : 8;
  const comp = {
    id: "u1",
    kind,
    catalogUid: kind,
    pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })),
    params: kind === "lm386" ? { gain } : {},
  };
  const spec = SPECS[kind]!;
  const power = (xs: Float64Array) => {
    const vcc = xs[vccPin - 1]!;
    const gnd = xs[3]!;
    const vSupply = vcc - gnd;
    const powered = vSupply >= spec.min * 0.9 && vSupply <= spec.max * 1.1;
    return { powered, vccPin: String(vccPin), gndPin: "4", vcc, gnd, vSupply: Math.max(0, vSupply) };
  };
  const icState = new Map<string, Record<string, number>>();
  const xs = new Float64Array([...v, 0, 0]);
  let a = new Array(100).fill(0);
  let b = new Array(10).fill(0);
  const rows = kind === "lm386" ? [8] : [8, 9];
  for (let it = 0; it < 40; it++) {
    a = new Array(100).fill(0);
    b = new Array(10).fill(0);
    const ctx = {
      pinNode: (_id: string, pin: string) => Number(pin) - 1,
      vAt: (s: Float64Array, i: number) => (i < 0 ? 0 : s[i]!),
      icPowerInfo: (_c: unknown, s: Float64Array) => power(s),
      vsrcRow: (id: string) => (id.endsWith(":op0") ? 8 : id.endsWith(":op1") ? 9 : undefined),
      mna: {
        add: (r: number, c: number, val: number) => { a[r * 10 + c] += val; },
        addB: (r: number, val: number) => { b[r] += val; },
      },
      state: { icState },
    } as unknown as DeviceContext;
    // Fresh pole state (u NaN), the steady state's committed current.
    icState.set("u1", { reg1: 0, d1: NaN, u1: NaN, limit1: 0, i1: xs[8]!, reg2: 0, d2: NaN, u2: NaN, limit2: 0, i2: xs[9]! });
    model.stamp!(ctx, comp as never, xs, 1e-12);
    let moved = false;
    for (const k of rows) {
      let s = b[k]!;
      for (let j = 0; j < 8; j++) s -= a[k * 10 + j]! * xs[j]!;
      const xk = s / a[k * 10 + k]!;
      if (Math.abs(xk - xs[k]!) > 1e-15 * Math.max(1, Math.abs(xk))) moved = true;
      xs[k] = xk;
    }
    if (!moved && it > 1) break;
    if (it === 39) throw new Error(`no fixed point for ${kind} ${v}`);
  }
  const cur: number[] = [];
  for (let r = 0; r < 8; r++) {
    let s = -b[r]!;
    for (let j = 0; j < 10; j++) s += a[r * 10 + j]! * xs[j]!;
    cur.push(s);
  }
  return { cur, x: [xs[8]!, xs[9]!] };
}

const rows: string[] = [];
for (const kind of ["lm358", "mcp6002", "lm386"]) {
  const gains = kind === "lm386" ? [20, 50, 200] : [0];
  const supplies: [number, number][] = kind === "lm386"
    ? [[6, 0], [12, 0], [9, 1], [3, 0], [14, 0]]
    : kind === "mcp6002" ? [[5, 0], [3.3, 0], [1.5, 0], [5, 1], [7, 0]] : [[5, 0], [12, 0], [2.5, 0], [15, 3], [36, 0]];
  for (const gain of gains) {
    for (const [vcc, gnd] of supplies) {
      const mid = gnd + (vcc - gnd) / 2;
      for (const d of [0, 1e-6, -1e-6, 2e-5, -2e-5, 1e-3, -1e-3, 0.05, -0.05]) {
        for (const vo of [gnd, mid, vcc, gnd - 2, vcc + 2, mid + 1.5, mid - 1.5]) {
          const v = new Array(8).fill(0);
          v[3] = gnd;
          if (kind === "lm386") {
            v[0] = mid; v[6] = mid; v[7] = mid;
            v[1] = mid; v[2] = mid + d; v[4] = vo; v[5] = vcc;
          } else {
            v[1] = mid; v[2] = mid + d; v[0] = vo;
            v[5] = mid - 0.3; v[4] = mid - 0.3 - d / 2; v[6] = vo === gnd ? vcc : gnd;
            v[7] = vcc;
          }
          const { cur, x } = classic(kind, gain, v);
          const code = kind === "lm358" ? 41 : kind === "mcp6002" ? 42 : 43;
          rows.push(`    (${code}, ${fmt(gain)}, [${v.map(fmt).join(", ")}], [${cur.map(fmt).join(", ")}], [${x.map(fmt).join(", ")}]),`);
        }
      }
    }
  }
}
const lines: string[] = [];
lines.push("// GENERATED by scripts/gen-w3o-golden.ts -- do not hand-edit.");
lines.push("// Classic's dualOpAmpModel and lm386Model at the operating-point setting (see the script's header).");
lines.push("/// (kind code, lm386 gain, pin voltages 1..8, current INTO the device at pins 1..8, branch currents [x0, x1]).");
lines.push("#[allow(clippy::type_complexity)]");
lines.push("pub const OPAMP_ROWS: &[(u32, f64, [f64; 8], [f64; 8], [f64; 2])] = &[");
lines.push(...rows);
lines.push("];");
fs.writeFileSync(outPath, lines.join("\n") + "\n");
console.log(`wrote ${rows.length} op-amp rows to ${path.relative(process.cwd(), outPath)}`);
