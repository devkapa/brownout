/**
 * W3-R: the `linear_reg` (code 115) and `lm317` (code 116) records, one regime
 * kernel for both (core/src/devices/regulator.rs; w3-classic-semantics section 13).
 *
 * Pins `[in, ref, out, datum, X]`: `ref` is the `gnd` pin of the fixed part and the
 * `adj` pin of the LM317; the datum is node 0, where the LM317's 100 kohm adjust
 * pull-down returns (classic `stampResistor(adj, ground, 1e5)`, AR:1430); `X` is the
 * part's internal node (topology.ts), the branch unknown `x[k]` in amperes (W3R3).
 * No net names it, so no readout reads it.
 * Params `[vreg, vdropout, iLimit, iq, r_pull]`, read as classic reads them
 * (AR:1293-1295, 1425-1427: `Number(param ?? default)`, nothing clamped) with the
 * quiescent current from classic's own `regulatorQuiescentCurrent` (an explicit
 * param, else the exact-uid table, else 0; Q-W3-70).
 */
import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { regulatorQuiescentCurrent } from "../../sim/engine/sim-engine.js";
import type { ProgramPinInput } from "../format.js";
import { buildPinRecord, openPinHashPrefix, deadBandHashPrefix, regulatorBranchNodeKey, type CoreNodeBuild } from "./topology.js";

type SimComponent = SimCircuit["components"][number];

export type RegulatorCompileResult =
  | { ok: true; pins: ProgramPinInput[]; params: number[] }
  | { ok: false; reason: string };

/** Classic's defaults (AR:1293-1295, 1425-1427). */
export const REGULATOR_DEFAULTS = {
  linear_reg: { ref: "gnd", vreg: "vout", vregDefault: 5.0, vdropout: 2.0, iLimit: 1.0, rPull: 0 },
  lm317: { ref: "adj", vreg: "vref", vregDefault: 1.25, vdropout: 2.0, iLimit: 1.5, rPull: 1e5 },
} as const;

/** The datum pin: node 0, never open. */
const DATUM_PIN: ProgramPinInput = { node: 0, open: false, openHigh: false, openHash: 0, deadHash: 0 };

export function compileRegulator(
  built: CoreNodeBuild,
  openKeys: ReadonlySet<string>,
  component: SimComponent,
): RegulatorCompileResult {
  const kind = component.kind as keyof typeof REGULATOR_DEFAULTS;
  const d = REGULATOR_DEFAULTS[kind];
  const order = ["in", d.ref, "out"];
  const ids = new Set(component.pins.map((p) => p.id));
  const missing = order.find((id) => !ids.has(id));
  if (missing !== undefined) {
    return { ok: false, reason: `malformed:${component.id}:missing-pin-${missing}` };
  }
  const params = component.params ?? {};
  const vreg = Number(params[d.vreg] ?? d.vregDefault);
  const vdropout = Number(params.vdropout ?? d.vdropout);
  const iLimit = Number(params.iLimit ?? d.iLimit);
  for (const [name, value] of [[d.vreg, vreg], ["vdropout", vdropout], ["iLimit", iLimit]] as const) {
    if (!Number.isFinite(value)) return { ok: false, reason: `malformed:${component.id}:non-finite-${name}` };
  }
  const x = built.internalNodes.get(regulatorBranchNodeKey(component.id));
  if (x === undefined) {
    // buildCoreNodes allocates one per regulator with two pins or more, so this is a compiler bug.
    throw new Error(`compileRegulator: ${component.id} has no branch node`);
  }
  const xPin: ProgramPinInput = { node: x, open: false, openHigh: false, openHash: openPinHashPrefix(component.id, "\u0000x"), deadHash: deadBandHashPrefix(component.id, "\u0000x") };
  return {
    ok: true,
    pins: [...order.map((id) => buildPinRecord(built, openKeys, component.kind, component.id, id)), DATUM_PIN, xPin],
    params: [vreg, vdropout, iLimit, regulatorQuiescentCurrent(component), d.rPull],
  };
}
