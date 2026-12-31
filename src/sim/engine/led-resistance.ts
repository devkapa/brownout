import type { ElectricalSpecs } from "../../circuit/types.js";
import { getPartLibrary, getPartLibraryVersion } from "../../parts/part-library.js";

/**
 * The series resistance of an LED junction, ohms (core/README.md, LEDs
 * point 18). Both engines resolve it here.
 */

/** A library part's resistance and the current its die is rated for. */
interface Die {
  rs: number;
  ifMax: number | undefined;
}

const NO_RESISTANCE: Die = { rs: 0, ifMax: undefined };

/** Two forward voltages further apart than this are two materials, not the spread of one (V). */
const SAME_DIE_VOLTS = 0.5;

/** The colours of an `rgb_led`'s dice; a `bicolor_led` names its own. */
const RGB_COLORS: Record<string, string> = { vf_r: "red", vf_g: "green", vf_b: "blue" };

function colorOf(value: unknown): string {
  return String(value ?? "").trim().toLowerCase();
}

let dieCache = new Map<ElectricalSpecs | undefined, Map<string, Die>>();
let dieCacheVersion = 0;

/**
 * The die an LED of this colour and forward voltage is made of. Those two are
 * params and can be edited apart from the part they came with (a red LED
 * recoloured blue is still a `led-red` with new params), so the part's own
 * resistance holds only while they are still its own. Otherwise the library
 * LED of that colour, or, for a colour or a voltage the library does not
 * have, the one nearest in voltage: the voltage tells the material.
 */
function dieFor(own: ElectricalSpecs | undefined, color: string, vf: number): Die {
  if (dieCacheVersion !== getPartLibraryVersion()) {
    dieCache = new Map();
    dieCacheVersion = getPartLibraryVersion();
  }
  let byLook = dieCache.get(own);
  if (!byLook) dieCache.set(own, (byLook = new Map()));
  const key = `${color}|${vf}`;
  let die = byLook.get(key);
  if (!die) byLook.set(key, (die = findDie(own, color, vf)));
  return die;
}

function findDie(own: ElectricalSpecs | undefined, color: string, vf: number): Die {
  let sameColor: Die | undefined;
  let nearest = NO_RESISTANCE;
  let nearestVolts = Infinity;
  for (const part of getPartLibrary()) {
    const specs = part.electrical_specs;
    if (part.kind !== "led" || !specs) continue;
    const off = Math.abs(Number(specs.vf ?? part.default_params.vf ?? 1.8) - vf);
    const partColor = colorOf(part.default_params.color);
    if (specs === own && off <= SAME_DIE_VOLTS && (color === "" || partColor === "" || partColor === color)) {
      return { rs: specs.rs ?? 0, ifMax: specs.if_max };
    }
    if (specs.rs === undefined) continue;
    const die = { rs: specs.rs, ifMax: specs.if_max };
    if (color !== "" && partColor === color && off <= SAME_DIE_VOLTS) sameColor ??= die;
    if (off < nearestVolts) {
      nearest = die;
      nearestVolts = off;
    }
  }
  return sameColor ?? nearest;
}

/**
 * A library value belongs to a die rated `if_max`, and a part re-rated by
 * `iRated` is a die of another area: its resistance goes as the inverse of
 * the rating, as its saturation current goes with it. An authored value is
 * used as it is. At most half of `Vf` can be across the resistance at the
 * rated current, so the junction always keeps a forward voltage of its own.
 */
function resolve(authored: unknown, die: Die, iRated: number, vf: number): number {
  const rs = authored !== undefined ? Number(authored) : die.rs * ((die.ifMax ?? iRated) / iRated);
  if (!(rs > 0 && iRated > 0 && vf > 0)) return 0;
  return Math.min(rs, (0.5 * vf) / iRated);
}

type Params = { params: Record<string, unknown>; catalogUid?: string };

/**
 * An `led`'s; `vf25` and `iRated` are as resolved. `specs` count as its own
 * only when it names its part: for one that does not, they may be a fallback
 * (the resolver answers `led-red` when nothing matches).
 */
export function ledSeriesResistance(comp: Params, specs: ElectricalSpecs | undefined, vf25: number, iRated: number): number {
  const { rs, color } = comp.params;
  const die = rs !== undefined ? NO_RESISTANCE : dieFor(comp.catalogUid ? specs : undefined, colorOf(color), vf25);
  return resolve(rs, die, iRated, vf25);
}

/** One channel of an `rgb_led` or `bicolor_led`, named by its voltage param: `rs_r` beside `vf_r`, `rs1` beside `vf1`. */
export function ledChannelResistance(comp: Params, vfParam: string, vf25: number, iRated: number): number {
  const rs = comp.params[vfParam.replace("vf", "rs")];
  const color = RGB_COLORS[vfParam] ?? comp.params[vfParam.replace("vf", "color")];
  return resolve(rs, rs !== undefined ? NO_RESISTANCE : dieFor(undefined, colorOf(color), vf25), iRated, vf25);
}

/** A 7-segment display's segment: the display's own part's value. */
export function seg7SeriesResistance(comp: Params, specs: ElectricalSpecs | undefined, vf25: number, iRated: number): number {
  return resolve(comp.params.rs, { rs: specs?.rs ?? 0, ifMax: specs?.if_max }, iRated, vf25);
}
