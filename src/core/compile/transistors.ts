/**
 * Compiles W3-T1's `bjt_npn` (code 110) and `bjt_pnp` (code 111) into the BJT
 * record (CORE_BJT_PARAM). Classic registers both as `bjtModel`
 * (src/sim/engine/devices/semiconductors.ts), and every read below is that
 * handler's own expression (w3-classic-semantics.md sections 1.2 and 3.1):
 * - `Is`, `betaF`, `betaR`, `nF`, `nR`: params, then the literal (rule 1:
 *   1e-16, 100, 1, 1, 1; the catalog's `Is = 1e-14` reaches a part only
 *   through its placed params, Q-W3-11);
 * - `earlyVoltage`: `modelParam` (rule 3): params, then the exact-uid
 *   catalog part's `default_params`, then 0 (no Early effect).
 *
 * Pins are POSITIONAL (`pins[0]` collector, `pins[1]` base, `pins[2]`
 * emitter, SC:739-748); a part with fewer than three is declined, as classic
 * stamps and reads nothing for it. An open base is compiled with its pin's
 * open flag: the kernel is then absent (Q-W3-14). The declines past that are
 * the values classic divides by: a non-finite value, a zero or negative
 * beta or emission coefficient, a negative `Is`.
 *
 * Ambient: `Is(T)` and `Vt` are taken at the load's ambient (the engine's
 * AMBIENT_AT_LOAD_KINDS), as classic's per-load junction cache is.
 */

import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { buildPinRecord, type CoreNodeBuild } from "./topology.js";
import { catalogParam } from "./catalog.js";
import type { LedCompileResult } from "./leds.js";

type SimComponent = SimCircuit["components"][number];

/** `bjtModel`'s literals. */
export const BJT_DEFAULTS = { Is: 1e-16, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 0 } as const;

export type BjtCompileResult = LedCompileResult;

export function compileBjt(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): BjtCompileResult {
  if (component.pins.length < 3) {
    return { ok: false, reason: `malformed:${component.id}:too-few-pins` };
  }
  const p = component.params;
  const values = {
    Is: Number(p.Is ?? BJT_DEFAULTS.Is),
    betaF: Number(p.betaF ?? BJT_DEFAULTS.betaF),
    betaR: Number(p.betaR ?? BJT_DEFAULTS.betaR),
    nF: Number(p.nF ?? BJT_DEFAULTS.nF),
    nR: Number(p.nR ?? BJT_DEFAULTS.nR),
    earlyVoltage: Number(catalogParam(component, "earlyVoltage", BJT_DEFAULTS.earlyVoltage)),
  };
  for (const [name, v] of Object.entries(values)) {
    if (!Number.isFinite(v)) {
      return { ok: false, reason: `malformed:${component.id}:non-finite-${name}` };
    }
  }
  for (const name of ["betaF", "betaR", "nF", "nR"] as const) {
    if (values[name] <= 0) {
      return { ok: false, reason: `malformed:${component.id}:non-positive-${name}` };
    }
  }
  if (values.Is < 0) {
    return { ok: false, reason: `malformed:${component.id}:negative-Is` };
  }
  return {
    ok: true,
    pins: [0, 1, 2].map((i) => buildPinRecord(built, openKeys, component.kind, component.id, component.pins[i]!.id)),
    params: [values.Is, values.betaF, values.betaR, values.nF, values.nR, values.earlyVoltage],
  };
}
