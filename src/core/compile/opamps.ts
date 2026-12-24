/**
 * Compiles W3-O's op-amps, `lm358` (code 41), `mcp6002` (42) and `lm386`
 * (43), into their kernel records (core/src/devices/opamp.rs; classic's
 * `dualOpAmpModel` and `lm386Model`, src/sim/engine/devices/amps-regulators.ts
 * 759-1174, AR below).
 *
 * Pins: eight in catalog order `1..8`, read by id as classic reads them
 * (`ctx.pinNode(comp.id, "3")`). Dual: `OUT1, IN1-, IN1+, GND, IN2+, IN2-,
 * OUT2, VCC`; lm386: `GAIN, IN-, IN+, GND, OUT, VS, BYPASS, GAIN` (1, 7 and 8
 * stamp nothing in classic, nor in the kernel).
 *
 * Params `[vcc_min, vcc_max, gain, r_out, i_src, i_snk, i_q, gbw, slew]`:
 * - `vcc_min`, `vcc_max`: classic's `_icPowerInfo` (SE:6960-7016) reads the
 *   catalog `vcc_range.min ?? 2` and `.max ?? 18`;
 * - `gain`: `max(1, openLoopGain)` (AR:114-121), the lm386's `max(1,
 *   params.gain ?? 20)` (AR:1034-1035);
 * - `r_out` `max(0.01, outputResistance)`, the limits, `gbw` and `slew`:
 *   `opAmpModelParams` (AR:114-137) over `OPAMP_MODEL_DEFAULTS` (AR:75-105),
 *   each a `params.*` override when finite and non-negative;
 * - `i_q`: `analogIcQuiescentCurrent` (SE:1797-1800), the catalog
 *   `quiescent_current_a`.
 *
 * An open VCC or GND pin is declined: classic reads it as `suppliesConnected`
 * false (unpowered), which the kernel, reading only node voltages, does not
 * reproduce (as compile/comparators.ts declines the lm393's).
 */

import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { analogIcQuiescentCurrent, specsForComponent } from "../../sim/engine/sim-engine.js";
import type { ProgramPinInput } from "../format.js";
import { buildPinRecord, isOpenPin, type CoreNodeBuild } from "./topology.js";

type SimComponent = SimCircuit["components"][number];

export type OpAmpKind = "lm358" | "mcp6002" | "lm386";

export type OpAmpCompileResult = { ok: true; pins: ProgramPinInput[]; params: number[] } | { ok: false; reason: string };

/** The catalog pin ids in record order (core/src/devices/opamp.rs). */
export const OPAMP_PIN_ORDER = ["1", "2", "3", "4", "5", "6", "7", "8"] as const;

/** `_icPowerInfo`'s defaults when `vcc_range` lacks a bound (SE:6986-6987). */
export const OPAMP_DEFAULT_VCC_MIN = 2.0;
export const OPAMP_DEFAULT_VCC_MAX = 18.0;

/** Classic's `OPAMP_MODEL_DEFAULTS` (AR:75-105). */
export const OPAMP_DEFAULTS: Readonly<Record<OpAmpKind, { openLoopGain: number; gbwHz: number; slewRate: number; sourceCurrentLimit: number; sinkCurrentLimit: number; outputResistance: number }>> = {
  lm358: { openLoopGain: 100_000, gbwHz: 1_000_000, slewRate: 300_000, sourceCurrentLimit: 0.04, sinkCurrentLimit: 0.02, outputResistance: 50 },
  mcp6002: { openLoopGain: 100_000, gbwHz: 1_000_000, slewRate: 600_000, sourceCurrentLimit: 0.023, sinkCurrentLimit: 0.023, outputResistance: 50 },
  lm386: { openLoopGain: 20, gbwHz: 6_000_000, slewRate: 300_000, sourceCurrentLimit: 0.25, sinkCurrentLimit: 0.25, outputResistance: 2 },
};

/** Classic's `nonNegativeParam` (AR:107-110). */
function nonNegative(value: unknown, fallback: number): number {
  const parsed = Number(value);
  return Number.isFinite(parsed) && parsed >= 0 ? parsed : fallback;
}

export function isOpAmpKind(kind: string): kind is OpAmpKind {
  return kind === "lm358" || kind === "mcp6002" || kind === "lm386";
}

export function compileOpAmp(built: CoreNodeBuild, openKeys: ReadonlySet<string>, component: SimComponent): OpAmpCompileResult {
  const kind = component.kind as OpAmpKind;
  const ids = new Set(component.pins.map((p) => p.id));
  const missing = OPAMP_PIN_ORDER.find((id) => !ids.has(id));
  if (missing !== undefined) {
    return { ok: false, reason: `malformed:${component.id}:missing-pin-${missing}` };
  }
  const specs = specsForComponent(component);
  const vccMin = Number(specs?.vcc_range?.min ?? OPAMP_DEFAULT_VCC_MIN);
  const vccMax = Number(specs?.vcc_range?.max ?? OPAMP_DEFAULT_VCC_MAX);
  if (!Number.isFinite(vccMin) || !Number.isFinite(vccMax) || vccMin <= 0 || vccMax < vccMin) {
    return { ok: false, reason: `malformed:${component.id}:vcc-range` };
  }
  const supplies = kind === "lm386" ? ["6", "4"] : ["8", "4"];
  for (const supply of supplies) {
    if (isOpenPin(openKeys, built.pinNode, component.id, supply)) {
      return { ok: false, reason: `unsupported-feature:opamp-open-supply:${component.id}` };
    }
  }
  const d = OPAMP_DEFAULTS[kind];
  const p = component.params as Record<string, unknown>;
  const gain = kind === "lm386" ? Math.max(1, Number(p.gain ?? 20)) : Math.max(1, nonNegative(p.openLoopGain, d.openLoopGain));
  if (!Number.isFinite(gain)) {
    return { ok: false, reason: `malformed:${component.id}:gain` };
  }
  const params = [
    vccMin,
    vccMax,
    gain,
    Math.max(0.01, nonNegative(p.outputResistance, d.outputResistance)),
    nonNegative(p.sourceCurrentLimit, d.sourceCurrentLimit),
    nonNegative(p.sinkCurrentLimit, d.sinkCurrentLimit),
    analogIcQuiescentCurrent(component),
    nonNegative(p.gbw, d.gbwHz),
    nonNegative(p.slewRate, d.slewRate),
  ];
  return {
    ok: true,
    pins: OPAMP_PIN_ORDER.map((id) => buildPinRecord(built, openKeys, component.kind, component.id, id)),
    params,
  };
}
