/**
 * Compiles W3-F's kinds into their kernel records (core/README.md kind table,
 * core/src/devices/{jfet,opto,thyristor,analog_switch}.rs). Every read is
 * classic's own (src/sim/engine/devices/model-families.ts):
 * - `njfet`, `pjfet` (120, 121): `jfetParams` (`vto = -max(0.05, |vto|)`,
 *   `idss = max(1e-9, .)`, `lambda = max(0, .)`, `Is = max(1e-30, .)`;
 *   literals -2, 0.01, 0, 1e-14), pins `[d, g, s]` by id;
 * - `opto_npn` (122): `optoParams` (`ctr = max(0, .)`, `betaF = max(1, .)`;
 *   literals ctr 1, betaF 100, vf 1.2, iRated 0.02) and the transistor's `Is`
 *   (literal 1e-16), pins `[led_a, led_k, c, e]` by id and the internal base
 *   node (compile/topology.ts allocates it as classic's `internalNodes`);
 * - `scr`, `triac` (123, 124): `thyristorParams` (`vgt >= 0.3`, `igt >=
 *   1e-6`, `ih >= 1e-6`, `vtm >= 0.1`, `ron >= 1e-3`; literals 0.7, 5e-3,
 *   5e-3, 1.2, 0.1), pins `[a, k, g]` / `[mt1, mt2, g]` by id;
 * - `analog_switch` (125): `analogSwitchResistances` (`ron = max(1e-3, .)`,
 *   literal 100; `roff > 0 ? max(1, roff) : 1e9`), pins `[a, b, ctrl]` by id.
 *
 * Classic stamps nothing for a part with fewer pins than its stamp needs; the
 * compiler declines it (`too-few-pins`), and a missing pin id or a
 * non-finite value as malformed. The laws' `Vt` and `Is(T)` are taken at the
 * load's ambient (engine.ts AMBIENT_AT_LOAD_KINDS).
 */

import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import type { ProgramPinInput } from "../format.js";
import { buildPinRecord, deadBandHashPrefix, openPinHashPrefix, type CoreNodeBuild } from "./topology.js";

type SimComponent = SimCircuit["components"][number];

export type W3fCompileResult =
  | { ok: true; pins: readonly ProgramPinInput[]; params: readonly number[] }
  | { ok: false; reason: string };

export const JFET_PIN_ORDER = ["d", "g", "s"] as const;
export const OPTO_PIN_ORDER = ["led_a", "led_k", "c", "e"] as const;
export const SCR_PIN_ORDER = ["a", "k", "g"] as const;
export const TRIAC_PIN_ORDER = ["mt1", "mt2", "g"] as const;
export const ANALOG_SWITCH_PIN_ORDER = ["a", "b", "ctrl"] as const;

function byId(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent, order: readonly string[], minPins: number): W3fCompileResult | ProgramPinInput[] {
  if (component.pins.length < minPins) {
    return { ok: false, reason: `malformed:${component.id}:too-few-pins` };
  }
  const ids = new Set(component.pins.map((p) => p.id));
  const missing = order.find((id) => !ids.has(id));
  if (missing !== undefined) {
    return { ok: false, reason: `malformed:${component.id}:missing-pin-${missing}` };
  }
  return order.map((id) => buildPinRecord(built, openKeys, component.kind, component.id, id));
}

function finite(component: SimComponent, values: Record<string, number>): W3fCompileResult | undefined {
  for (const [name, v] of Object.entries(values)) {
    if (!Number.isFinite(v)) return { ok: false, reason: `malformed:${component.id}:non-finite-${name}` };
  }
  return undefined;
}

function record(pins: W3fCompileResult | ProgramPinInput[], component: SimComponent, values: Record<string, number>): W3fCompileResult {
  if (!Array.isArray(pins)) return pins;
  return finite(component, values) ?? { ok: true, pins, params: Object.values(values) };
}

export function compileJfet(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): W3fCompileResult {
  const p = component.params;
  return record(byId(built, openKeys, component, JFET_PIN_ORDER, 3), component, {
    vto: -Math.max(0.05, Math.abs(Number(p.vto ?? -2))),
    idss: Math.max(1e-9, Number(p.idss ?? 0.01)),
    lambda: Math.max(0, Number(p.lambda ?? 0)),
    Is: Math.max(1e-30, Number(p.Is ?? 1e-14)),
  });
}

/** The pin of the opto's internal base node: never open, keyed on a pin id no part can declare (a NUL first). */
function internalBasePin(node: number, componentId: string): ProgramPinInput {
  return { node, open: false, openHigh: false, openHash: openPinHashPrefix(componentId, "\u0000b"), deadHash: deadBandHashPrefix(componentId, "\u0000b") };
}

export function compileOpto(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): W3fCompileResult {
  const pins = byId(built, openKeys, component, OPTO_PIN_ORDER, 4);
  if (!Array.isArray(pins)) return pins;
  const b = built.internalNodes.get(component.id);
  if (b === undefined) {
    throw new Error(`compileOpto: ${component.id} has no internal node`);
  }
  const p = component.params;
  const values = {
    ctr: Math.max(0, Number(p.ctr ?? 1.0)),
    betaF: Math.max(1, Number(p.betaF ?? 100)),
    vf: Number(p.vf ?? 1.2),
    iRated: Number(p.iRated ?? 0.02),
    Is: Number(p.Is ?? 1e-16),
  };
  const bad = finite(component, values);
  if (bad) return bad;
  for (const name of ["vf", "iRated", "Is"] as const) {
    // Classic anchors the LED's Is on (vf, iRated) and scales the transistor's: a zero or negative one is no junction.
    if (values[name] <= 0) return { ok: false, reason: `malformed:${component.id}:non-positive-${name}` };
  }
  return { ok: true, pins: [...pins, internalBasePin(b, component.id)], params: Object.values(values) };
}

export function compileThyristor(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): W3fCompileResult {
  const p = component.params;
  return record(byId(built, openKeys, component, component.kind === "triac" ? TRIAC_PIN_ORDER : SCR_PIN_ORDER, 3), component, {
    vgt: Math.max(0.3, Number(p.vgt ?? 0.7)),
    igt: Math.max(1e-6, Number(p.igt ?? 0.005)),
    ih: Math.max(1e-6, Number(p.ih ?? 0.005)),
    vtm: Math.max(0.1, Number(p.vtm ?? 1.2)),
    ron: Math.max(1e-3, Number(p.ron ?? 0.1)),
  });
}

export function compileAnalogSwitch(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): W3fCompileResult {
  const roff = Number(component.params.roff ?? 1e9);
  return record(byId(built, openKeys, component, ANALOG_SWITCH_PIN_ORDER, 3), component, {
    ron: Math.max(1e-3, Number(component.params.ron ?? 100)),
    // Classic: a zero, negative or NaN roff falls back to isolation (1e9), never a floor.
    roff: roff > 0 ? Math.max(1, roff) : 1e9,
  });
}
