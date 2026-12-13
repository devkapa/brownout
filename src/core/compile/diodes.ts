/**
 * Compiles W3-D1's `diode` (code 35) and `schottky_diode` (code 36) into the
 * `led` record (CORE_LED_PARAM). Classic registers both as `diodeModel`, whose
 * stamp and commit are `stampShockleyJunction` / `commitShockleyJunctionCurrent`
 * with `isLed` false (src/sim/engine/devices/semiconductors.ts), so every read
 * below is that body's own expression with the diode literals
 * (w3-classic-semantics.md section 1.2 and 2.1.1):
 * - `vf`: params, then `specs.vf`, then 0.7;
 * - `n`: params, then `N_DIODE` = 1 (specs not read);
 * - `iRated`: params, then `specs.if_max`, then 0.1;
 * - `Is`: params only; absent means "derive from vf at iRated" (`isSet` 0).
 *
 * Pins are POSITIONAL (`pins[0]` anode, `pins[1]` cathode, SC:356-357), and a
 * part with fewer than two declared pins is declined, as classic stamps
 * nothing for it (SC:355). The declines are compileLed's: a non-finite value,
 * or `n <= 0` (classic divides by `n * Vt`).
 *
 * No thermal record, no rating, no failure: classic has no thermal profile and
 * no `updateFailures` hook for these kinds (section 1.7).
 */

import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { specsForComponent } from "../../sim/engine/sim-engine.js";
import { buildPinRecord, type CoreNodeBuild } from "./topology.js";
import type { LedCompileResult } from "./leds.js";

type SimComponent = SimCircuit["components"][number];

/** The diode literals of `stampShockleyJunction` with `isLed` false. */
export const DIODE_DEFAULT_VF = 0.7;
export const DIODE_DEFAULT_N = 1;
export const DIODE_DEFAULT_I_RATED = 0.1;

export function compileDiode(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): LedCompileResult {
  if (component.pins.length < 2) {
    return { ok: false, reason: `malformed:${component.id}:too-few-pins` };
  }
  const specs = specsForComponent(component);
  const p = component.params;

  const vf = Number(p.vf ?? specs?.vf ?? DIODE_DEFAULT_VF);
  if (!Number.isFinite(vf)) {
    return { ok: false, reason: `malformed:${component.id}:non-finite-vf` };
  }
  const n = Number(p.n ?? DIODE_DEFAULT_N);
  if (!Number.isFinite(n)) {
    return { ok: false, reason: `malformed:${component.id}:non-finite-n` };
  }
  if (n <= 0) {
    return { ok: false, reason: `malformed:${component.id}:non-positive-n` };
  }
  const iRated = Number(p.iRated ?? specs?.if_max ?? DIODE_DEFAULT_I_RATED);
  if (!Number.isFinite(iRated)) {
    return { ok: false, reason: `malformed:${component.id}:non-finite-iRated` };
  }
  const isSet = p.Is !== undefined ? 1 : 0;
  const is = isSet ? Number(p.Is) : 0;
  if (!Number.isFinite(is)) {
    return { ok: false, reason: `malformed:${component.id}:non-finite-is` };
  }
  // JS truthiness, as classic's `if (comp.params.burnt ...)`.
  const burnt = p.burnt ? 1 : 0;

  return {
    ok: true,
    pins: [
      buildPinRecord(built, openKeys, component.kind, component.id, component.pins[0]!.id),
      buildPinRecord(built, openKeys, component.kind, component.id, component.pins[1]!.id),
    ],
    params: [vf, n, iRated, isSet, is, burnt],
  };
}
