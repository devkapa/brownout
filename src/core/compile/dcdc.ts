/**
 * W3-X: the `dcdc_converter` record (code 117), one regime kernel
 * (core/src/devices/dcdc.rs; w3-classic-semantics section 14).
 *
 * Pins `[in+, in-, out+, out-, X]` from classic's `in_pos`, `in_neg`, `out_pos`, `out_neg`; `X` is the part's
 * internal node (topology.ts), the branch unknown `x[k]` in amperes, as W3R3's regulators. The non-isolated
 * module's IN-/OUT- union (graph.ts) is buildNets' own, so both pins already name one node here.
 * Params `[vout, eta, iLimit, vinMin, vinMax, vdropout, hysteresis]`, read as classic reads them
 * (amps-regulators.ts `dcdcConverterModel`, `dcdcInputRange`, `dcdcBuckDropout`): `vout` and `iLimit` floored at
 * 0, `eta` clamped to [0.01, 1], the input window from the params, else the part's `vcc_range`, else 7-35 V.
 * `vdropout` is the identified buck's (`dcdc-buck-5v`, its exact catalog part) headroom, floored at 0; any other
 * converter is the legacy one, `-1`. `hysteresis` is the UVLO band (PLAN decision 8 (a), TI LM2596 SNVS124G
 * section 8.3.2, Figure 8-4: about the output voltage), so `vout`.
 */
import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { specsForComponent } from "../../sim/engine/sim-engine.js";
import type { ProgramPinInput } from "../format.js";
import { catalogParam, resolveComponentPart } from "./catalog.js";
import { buildPinRecord, openPinHashPrefix, deadBandHashPrefix, regulatorBranchNodeKey, type CoreNodeBuild } from "./topology.js";

type SimComponent = SimCircuit["components"][number];

export type DcdcCompileResult =
  | { ok: true; pins: ProgramPinInput[]; params: number[] }
  | { ok: false; reason: string };

const PIN_ORDER = ["in_pos", "in_neg", "out_pos", "out_neg"] as const;

/** Classic's `dcdcInputRange`. */
function inputRange(component: SimComponent): { min: number; max: number } {
  const declared = specsForComponent(component)?.vcc_range;
  const rawMin = Number(component.params.vinMin ?? declared?.min ?? 7);
  const rawMax = Number(component.params.vinMax ?? declared?.max ?? 35);
  const min = Number.isFinite(rawMin) ? Math.max(0, rawMin) : 7;
  const max = Number.isFinite(rawMax) ? Math.max(min, rawMax) : Math.max(min, 35);
  return { min, max };
}

/** Classic's `dcdcBuckDropout`, `-1` for the legacy converter. */
function buckDropout(component: SimComponent): number {
  if (resolveComponentPart(component)?.uid !== "dcdc-buck-5v") return -1;
  const raw = Number(catalogParam(component, "vdropout", 1.5));
  return Number.isFinite(raw) ? Math.max(0, raw) : 1.5;
}

export function compileDcdc(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): DcdcCompileResult {
  const ids = new Set(component.pins.map((p) => p.id));
  const missing = PIN_ORDER.find((id) => !ids.has(id));
  if (missing !== undefined) {
    return { ok: false, reason: `malformed:${component.id}:missing-pin-${missing}` };
  }
  const params = component.params ?? {};
  const vout = Math.max(0, Number(params.vout ?? 5.0));
  const iLimit = Math.max(0, Number(params.iLimit ?? 2.0));
  const eta = Math.max(0.01, Math.min(1, Number(params.eta ?? 0.85)));
  for (const [name, value] of [["vout", vout], ["iLimit", iLimit], ["eta", eta]] as const) {
    if (!Number.isFinite(value)) return { ok: false, reason: `malformed:${component.id}:non-finite-${name}` };
  }
  const { min, max } = inputRange(component);
  const x = built.internalNodes.get(regulatorBranchNodeKey(component.id));
  if (x === undefined) {
    // buildCoreNodes allocates one per converter with two pins or more, so this is a compiler bug.
    throw new Error(`compileDcdc: ${component.id} has no branch node`);
  }
  const xPin: ProgramPinInput = { node: x, open: false, openHigh: false, openHash: openPinHashPrefix(component.id, "\u0000x"), deadHash: deadBandHashPrefix(component.id, "\u0000x") };
  return {
    ok: true,
    pins: [...PIN_ORDER.map((id) => buildPinRecord(built, openKeys, component.kind, component.id, id)), xPin],
    params: [vout, eta, iLimit, min, max, buckDropout(component), vout],
  };
}
