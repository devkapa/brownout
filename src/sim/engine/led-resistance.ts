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

/** An LED within this of its part's hue is still that part's colour (degrees). */
const SAME_HUE = 15;

/** The hues LEDs are named by, degrees; -1 is white. */
const NAMED_HUES: Record<string, number> = {
  red: 0, orange: 39, amber: 32, yellow: 48, lime: 120, green: 120, blue: 240, white: -1,
};

/** A colour's hue in degrees, -1 for a white or a grey, undefined for no colour or one not known. */
function hueOf(value: unknown): number | undefined {
  const text = String(value ?? "").trim().toLowerCase();
  if (Object.hasOwn(NAMED_HUES, text)) return NAMED_HUES[text];
  let hex = /^#([0-9a-f]{3}|[0-9a-f]{6})$/.exec(text)?.[1];
  if (!hex) return undefined;
  if (hex.length === 3) hex = hex.replace(/./g, "$&$&");
  const [r, g, b] = [0, 2, 4].map((at) => parseInt(hex.slice(at, at + 2), 16)) as [number, number, number];
  const max = Math.max(r, g, b);
  const span = max - Math.min(r, g, b);
  if (span <= 0.15 * max) return -1;
  const sextant = max === r ? (g - b) / span : max === g ? 2 + (b - r) / span : 4 + (r - g) / span;
  return (60 * sextant + 360) % 360;
}

/** How far apart two hues are, 0 to 180 degrees; a white is 180 from every hue. */
function hueDistance(a: number, b: number): number {
  if (a < 0 || b < 0) return a === b ? 0 : 180;
  const off = Math.abs(a - b);
  return Math.min(off, 360 - off);
}

/**
 * The die an LED of this colour and forward voltage is made of. Those two are
 * params and can be edited apart from the part they came with (a red LED
 * recoloured blue is still a `led-red` with new params), so the part's own
 * resistance holds only while they are still its own. The voltage tells the
 * material first: the choice is among the library LEDs within
 * `SAME_DIE_VOLTS` of it, by the nearest hue and then the nearest voltage.
 * By hue and not by name, since one colour has many: "amber", "#ff8800" and
 * a drawing's tint of it. With no LED in reach, or no known colour, the one
 * nearest in voltage.
 */
function findDie(own: ElectricalSpecs | undefined, color: unknown, vf: number): Die {
  const hue = hueOf(color);
  let best = NO_RESISTANCE;
  let bestHueOff = Infinity;
  let bestVolts = Infinity;
  for (const part of getPartLibrary()) {
    const specs = part.electrical_specs;
    if (part.kind !== "led" || !specs) continue;
    const volts = Math.abs(Number(specs.vf ?? part.default_params?.vf ?? 1.8) - vf);
    const inReach = volts <= SAME_DIE_VOLTS;
    const partHue = hueOf(part.default_params?.color);
    if (specs === own && inReach && (hue === undefined || partHue === undefined || hueDistance(hue, partHue) <= SAME_HUE)) {
      return { rs: specs.rs ?? 0, ifMax: specs.if_max };
    }
    if (specs.rs === undefined) continue;
    // Out of reach sorts behind every hue; an unknown hue on either side behind every known one in reach.
    const hueOff = !inReach ? 1000 : hue === undefined || partHue === undefined ? 360 : hueDistance(hue, partHue);
    if (hueOff < bestHueOff || (hueOff === bestHueOff && volts < bestVolts)) {
      best = { rs: specs.rs, ifMax: specs.if_max };
      bestHueOff = hueOff;
      bestVolts = volts;
    }
  }
  return best;
}

/** A component's dice, one per channel, with what they were found from. */
interface Memo {
  version: number;
  own: ElectricalSpecs | undefined;
  color: unknown;
  vf: number;
  die: Die;
}

// The classic engine asks on every stamp. The memo is checked against what
// it was found from, so an in-place edit is seen.
const memos = new WeakMap<object, Memo[]>();

function dieFor(comp: object, channel: number, own: ElectricalSpecs | undefined, color: unknown, vf: number): Die {
  const version = getPartLibraryVersion();
  let channels = memos.get(comp);
  if (!channels) memos.set(comp, (channels = []));
  const hit = channels[channel];
  if (hit && hit.version === version && hit.own === own && hit.color === color && hit.vf === vf) return hit.die;
  const die = findDie(own, color, vf);
  channels[channel] = { version, own, color, vf, die };
  return die;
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
  const die = rs !== undefined ? NO_RESISTANCE : dieFor(comp, 0, comp.catalogUid ? specs : undefined, color, vf25);
  return resolve(rs, die, iRated, vf25);
}

/** The channels of an `rgb_led` and a `bicolor_led`, by their voltage params. A `bicolor_led` names its colours. */
const CHANNELS: Record<string, { at: number; rs: string; color?: string; colorParam?: string }> = {
  vf_r: { at: 0, rs: "rs_r", color: "red" },
  vf_g: { at: 1, rs: "rs_g", color: "green" },
  vf_b: { at: 2, rs: "rs_b", color: "blue" },
  vf1: { at: 0, rs: "rs1", colorParam: "color1" },
  vf2: { at: 1, rs: "rs2", colorParam: "color2" },
};

/** One channel of an `rgb_led` or `bicolor_led`, named by its voltage param: `rs_r` beside `vf_r`, `rs1` beside `vf1`. */
export function ledChannelResistance(comp: Params, vfParam: string, vf25: number, iRated: number): number {
  const channel = CHANNELS[vfParam]!;
  const rs = comp.params[channel.rs];
  if (rs !== undefined) return resolve(rs, NO_RESISTANCE, iRated, vf25);
  const color = channel.color ?? comp.params[channel.colorParam!];
  return resolve(undefined, dieFor(comp, channel.at, undefined, color, vf25), iRated, vf25);
}

/** A 7-segment display's segment: the display's own part's value. */
export function seg7SeriesResistance(comp: Params, specs: ElectricalSpecs | undefined, vf25: number, iRated: number): number {
  return resolve(comp.params.rs, { rs: specs?.rs ?? 0, ifMax: specs?.if_max }, iRated, vf25);
}
