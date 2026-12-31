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
    params: [vf, n, iRated, isSet, is, burnt, 0],
  };
}

/** The breakdown law's literals (SC:150-159, SC:224-232). */
export const ZENER_DEFAULT_VZ = 5.1;
export const BREAKDOWN_DEFAULT_IZ_KNEE = 0.005;
export const TVS_DEFAULT_VBR = 6.8;
/** The unidirectional TVS's forward drop, `junctionVf(1.1)` (SC:232; `params.vf` is not read). */
export const TVS_FORWARD_VF = 1.1;

/**
 * Compiles W3-D2's `zener_diode` (code 37) and `tvs_diode` (code 38) into the
 * `zener` record (CORE_ZENER_PARAM: vf, n, iRated, vz, izKnee, bidirectional,
 * burnt). Every read is the classic stamp's own expression
 * (src/sim/engine/devices/semiconductors.ts; w3-classic-semantics.md 2.2.1, 2.3.1):
 * - zener: `vf` params, then `specs.vf`, then 0.7; `vz` params then 5.1; `n`
 *   params then 1; `iRated` params, then `specs.if_max`, then 0.1; `iz_knee`
 *   params then 0.005 (`specs.iz_knee` is NOT read); `Is` is not honoured;
 *   `bidirectional` 0;
 * - tvs: `vbr` params then 6.8 (into `vz`); `bidirectional` nonzero is true;
 *   `iRated` params then 0.1 (specs NOT read); `iz_knee` params then 0.005;
 *   the forward drop is the literal 1.1 V and `n` is 1 (`params.vf`, `params.n`
 *   are ignored).
 * Pins are positional (`pins[0]` anode, `pins[1]` cathode); fewer than two
 * declines. A non-finite value or `n <= 0` declines, as compileDiode does.
 * Classic's `burnt` (and the zener's never-set `led_failed`) opens the part.
 */
export function compileBreakdownDiode(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): LedCompileResult {
  if (component.pins.length < 2) {
    return { ok: false, reason: `malformed:${component.id}:too-few-pins` };
  }
  const p = component.params;
  const zener = component.kind === "zener_diode";
  const specs = zener ? specsForComponent(component) : undefined;
  const values: [string, number][] = zener
    ? [
        ["vf", Number(p.vf ?? specs?.vf ?? DIODE_DEFAULT_VF)],
        ["n", Number(p.n ?? DIODE_DEFAULT_N)],
        ["iRated", Number(p.iRated ?? specs?.if_max ?? DIODE_DEFAULT_I_RATED)],
        ["vz", Number(p.vz ?? ZENER_DEFAULT_VZ)],
        ["iz_knee", Number(p.iz_knee ?? BREAKDOWN_DEFAULT_IZ_KNEE)],
      ]
    : [
        ["vf", TVS_FORWARD_VF],
        ["n", DIODE_DEFAULT_N],
        ["iRated", Number(p.iRated ?? DIODE_DEFAULT_I_RATED)],
        ["vbr", Number(p.vbr ?? TVS_DEFAULT_VBR)],
        ["iz_knee", Number(p.iz_knee ?? BREAKDOWN_DEFAULT_IZ_KNEE)],
      ];
  for (const [name, value] of values) {
    if (!Number.isFinite(value)) {
      return { ok: false, reason: `malformed:${component.id}:non-finite-${name}` };
    }
  }
  if (values[1]![1] <= 0) {
    return { ok: false, reason: `malformed:${component.id}:non-positive-n` };
  }
  const bidirectional = !zener && Number(p.bidirectional ?? 0) !== 0 ? 1 : 0;
  // JS truthiness, as classic's `if (comp.params.burnt ...)`.
  const burnt = p.burnt ? 1 : 0;

  return {
    ok: true,
    pins: [
      buildPinRecord(built, openKeys, component.kind, component.id, component.pins[0]!.id),
      buildPinRecord(built, openKeys, component.kind, component.id, component.pins[1]!.id),
    ],
    params: [...values.map(([, v]) => v), bidirectional, burnt],
  };
}
