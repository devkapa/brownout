/**
 * Compiles W3-C's `lm393` (code 44) and `tl431` (code 114) into their kernel
 * records (core/src/devices/comparator.rs, core/src/devices/shunt_ref.rs;
 * w3-classic-semantics.md sections 11 and 12).
 *
 * `lm393`: eight pins in catalog order `1..8` (`OUT1, IN1-, IN1+, GND, IN2+,
 * IN2-, OUT2, VCC`), read by id as classic's `lm393Model` reads them
 * (`ctx.pinNode(comp.id, "3")`, AR:1200-1235). Params `[vcc_min, vcc_max,
 * io_max]`: classic's `_icPowerInfo` (SE:6960-7016) reads `vcc_range.min ??
 * 2`, `vcc_range.max ?? 18` and `io_max`. A part without `vcc_range` never
 * gets here (compile/thermal.ts declines every 40-89 code without it). The
 * kernel's `R_out = max(50, min(1000, vS / (4 io_max)))` is classic's
 * `outputResistance`; classic falls back to 50 ohm when `io_max` is absent or
 * not positive, a case no catalog lm393 has, so it is declined here rather
 * than given a sentinel. An open VCC or GND pin is compiled with its open
 * flag (W3-C3): classic reads it as `suppliesConnected` false (unpowered, both
 * outputs released), and so does the kernel from the flag (W3-C2 declined it).
 *
 * `tl431`: pins `[ref, anode, cathode]` by id (SC:1073-1075); one param, the
 * ambient (classic's `ctx.junctionVt()` is `thermalVoltage(ambient)`), so the
 * kind bakes the ambient in at load (engine.ts AMBIENT_AT_LOAD_KINDS). With
 * the cathode on the ground net classic stamps nothing (`cathNode < 0`,
 * Q-W3-62) yet still publishes `I_ka` from REF and the anode; a missing record
 * would publish nothing, so that degenerate case is declined to classic.
 *
 * No thermal record, no rating: classic has no thermal profile for either
 * catalog part (thermal.ts declines one that has).
 */

import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { specsForComponent } from "../../sim/engine/sim-engine.js";
import type { ProgramPinInput } from "../format.js";
import { buildPinRecord, corePinKey, type CoreNodeBuild } from "./topology.js";

type SimComponent = SimCircuit["components"][number];

export type ComparatorCompileResult =
  | { ok: true; pins: ProgramPinInput[]; params: number[] }
  | { ok: false; reason: string };

/** The lm393's catalog pin ids in record order (core/src/devices/comparator.rs OUT1..VCC). */
export const LM393_PIN_ORDER = ["1", "2", "3", "4", "5", "6", "7", "8"] as const;
/** The tl431's pin ids in record order (core/src/devices/shunt_ref.rs REF, ANODE, CATHODE). */
export const TL431_PIN_ORDER = ["ref", "anode", "cathode"] as const;

/** `_icPowerInfo`'s defaults when `vcc_range` lacks a bound (SE:6986-6987). */
export const LM393_DEFAULT_VCC_MIN = 2.0;
export const LM393_DEFAULT_VCC_MAX = 18.0;

function missingPin(component: SimComponent, order: readonly string[]): string | undefined {
  const ids = new Set(component.pins.map((p) => p.id));
  return order.find((id) => !ids.has(id));
}

export function compileLm393(
  built: CoreNodeBuild,
  openKeys: ReadonlySet<string>,
  component: SimComponent,
  noSupplyReturn = false,
): ComparatorCompileResult {
  const missing = missingPin(component, LM393_PIN_ORDER);
  if (missing !== undefined) {
    return { ok: false, reason: `malformed:${component.id}:missing-pin-${missing}` };
  }
  const specs = specsForComponent(component);
  const vccMin = Number(specs?.vcc_range?.min ?? LM393_DEFAULT_VCC_MIN);
  const vccMax = Number(specs?.vcc_range?.max ?? LM393_DEFAULT_VCC_MAX);
  if (!Number.isFinite(vccMin) || !Number.isFinite(vccMax) || vccMin <= 0 || vccMax < vccMin) {
    return { ok: false, reason: `malformed:${component.id}:vcc-range` };
  }
  const ioMax = Number(specs?.io_max);
  if (!Number.isFinite(ioMax) || ioMax <= 0) {
    return { ok: false, reason: `unsupported-feature:lm393-no-io-max:${component.id}` };
  }
  // W3-C3: an unwired VCC (pin 8) or GND (pin 4) is compiled with its open
  // flag; the kernel reads it as classic's suppliesConnected false (unpowered,
  // both outputs released, no output_sag): core/src/devices/comparator.rs
  // `supply_open`. W3-C2 declined it. W3-C4: both pins wired but no supply return outside the chip (classic's
  // `_noSupplyReturnIds`, compile/sources.ts noSupplyReturnIds) is the same unpowered chip, carried as param 3.
  return {
    ok: true,
    pins: LM393_PIN_ORDER.map((id) => buildPinRecord(built, openKeys, component.kind, component.id, id)),
    params: [vccMin, vccMax, ioMax, noSupplyReturn ? 1 : 0],
  };
}

export function compileTl431(
  built: CoreNodeBuild,
  openKeys: ReadonlySet<string>,
  component: SimComponent,
  ambientC: number,
): ComparatorCompileResult {
  const missing = missingPin(component, TL431_PIN_ORDER);
  if (missing !== undefined) {
    return { ok: false, reason: `malformed:${component.id}:missing-pin-${missing}` };
  }
  if (built.pinNode.get(corePinKey(component.id, "cathode")) === 0) {
    return { ok: false, reason: `unsupported-feature:tl431-cathode-on-ground:${component.id}` };
  }
  return {
    ok: true,
    pins: TL431_PIN_ORDER.map((id) => buildPinRecord(built, openKeys, component.kind, component.id, id)),
    params: [ambientC],
  };
}
