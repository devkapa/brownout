/**
 * W2c: load carry-forward, the host's side (core/README.md, "Carry"; W2
 * design 2.1, rulings R57 D8 (a) and D9 (a)).
 *
 * `bo_engine_carry_take` reads per-device records off the old engine,
 * `[device, family, version, len, value x len]` (core/src/carry.rs). The
 * core knows device indices only; ids and nets live here. `mapCarry` moves
 * each record onto the new program's device by classic's own reload rules
 * (`SimEngine.load`, SE:2807-3200):
 * - by component id, kind-gated: an IC's state, its slow physics, its
 *   latched failures and output_sag windows carry only onto the same kind (a same-id kind swap
 *   starts from the new kind's defaults);
 * - a capacitor by id, else by the fingerprint of its two nets with itself
 *   left out (`netPairKey`, classic's own), its voltage's sign flipped with
 *   its orientation; an inductor's winding current the same way (classic's
 *   `inds`, SE:3077-3101);
 * - a coupled inductor's two winding currents, as one pair, and a crystal's
 *   records (Cs, Ls, C0) by id only, onto the same kind (classic's
 *   same-id-only carry for a multi-branch part, SE:3103-3131);
 * - a thermistor's body temperature by id only, onto a thermistor (classic's
 *   `thermalTemps`, SE:3274-3278);
 * - a device kernel's charges, one per terminal (pins, then internal
 *   unknowns), by id only, onto the same kind: the core refuses a family it
 *   does not know (R164), so dropping one here would load a charged part
 *   cold on every reload (N5 item 2);
 * - a buzzer's or speaker's detector by id, onto the same kind (classic's
 *   `icState` by id, W4A2);
 * - a regime device's held regime (`[coreKind, regime]`, W3-G2) the same
 *   way: the core seeds it onto its own kind only, so a clamped part comes
 *   back clamped;
 * - a battery's charge only onto the same authored charge and catalog part;
 * - a limited PSU's regime by id; a thermal model's temperature only onto
 *   the same catalog part and profile, the device's other slow state by id;
 * - an MCU board's token (the whole running board, held in the core) by id,
 *   onto the same kind with the same hex or an empty one (classic's reload
 *   keeps the running `ArduinoMcu` unless a new hex is uploaded, SE:3416);
 *   a `usb_power` toggle is such a reload.
 * A family or version this side does not know is dropped (the new device
 * starts cold).
 */
import { isRamKind, ramPreloadWords } from "../circuit/types.js";
import { MCU_BOARD_KINDS } from "./compile/boards.js";
import type { CompiledCircuit } from "./compile/index.js";
import type { SimCircuit } from "../sim/engine/sim-engine.js";
import { authoredBatteryCharge, netPairKey } from "../sim/engine/sim-engine.js";
import type { Net } from "../sim/engine/graph.js";

/** The record families (core/src/carry.rs). */
export const CARRY_FAMILY = {
  capacitor: 1,
  ic: 2,
  battery: 3,
  psu: 4,
  slow: 5,
  latch: 6,
  sag: 7,
  inductor: 8,
  coupled: 9,
  thermistor: 10,
  kernelCharge: 11,
  board: 12,
  kernelRegime: 13,
  audio: 14,
} as const;

/** Every family's layout version this side reads. */
export const CARRY_VERSION = 1;

const HEADER = 4;
/** In the slow layout `[failed, stress, temperature, shutdown, ptc_tripped, ptc_stress, ptc_rt, t_hold]`, the thermal model's three. */
const SLOW_TEMPERATURE = 2;
const SLOW_SHUTDOWN = 3;
const SLOW_T_HOLD = 7;

export interface CarryRecord {
  readonly device: number;
  readonly family: number;
  readonly version: number;
  readonly values: readonly number[];
}

/** One side of a reload: a circuit and what it compiled to. */
export interface CarrySource {
  readonly circuit: SimCircuit;
  readonly compiled: CompiledCircuit;
}

function whole(v: number, what: string, at: number): number {
  if (!Number.isInteger(v) || v < 0) throw new Error(`carry: ${what} ${v} at word ${at} is not a whole number`);
  return v;
}

/** Splits a carry buffer into its records. Throws on a malformed one. */
export function decodeCarry(buf: ArrayLike<number>): CarryRecord[] {
  const out: CarryRecord[] = [];
  let at = 0;
  while (at < buf.length) {
    if (at + HEADER > buf.length) throw new Error(`carry: a record header cut short at word ${at}`);
    const device = whole(buf[at]!, "device", at);
    const family = whole(buf[at + 1]!, "family", at);
    const version = whole(buf[at + 2]!, "version", at);
    const len = whole(buf[at + 3]!, "length", at);
    if (at + HEADER + len > buf.length) throw new Error(`carry: the record at word ${at} runs past the end`);
    out.push({ device, family, version, values: Array.from({ length: len }, (_, k) => buf[at + HEADER + k]!) });
    at += HEADER + len;
  }
  return out;
}

/** The buffer form of `records`, as the program's `CARRY` block holds them. */
export function encodeCarry(records: readonly CarryRecord[]): number[] {
  const out: number[] = [];
  for (const r of records) out.push(r.device, r.family, r.version, r.values.length, ...r.values);
  return out;
}

const KNOWN = new Set<number>(Object.values(CARRY_FAMILY));

function isEeprom(kind: string): boolean {
  return kind === "28c16" || kind === "28c256";
}

/** Whether two versions of a RAM hold the same preload (`params.contents`, decoded as both engines load it), none on both sides included. */
function samePreload(a: SimCircuit["components"][number] | undefined, b: SimCircuit["components"][number] | undefined): boolean {
  if (!a || !b || !isRamKind(a.kind) || a.kind !== b.kind) return false;
  const before = ramPreloadWords(a.kind, a.params.contents);
  const after = ramPreloadWords(a.kind, b.params.contents);
  if (!before || !after) return before === after;
  return before.every((word, i) => word === after[i]);
}

/** An EEPROM's authored image, as classic's load hashes it (`String(params.contents ?? "")`). */
function authoredContents(component: SimCircuit["components"][number] | undefined): string {
  return String(component?.params.contents ?? "");
}

/**
 * The EEPROMs of `to` whose state a reload from `from` carries (same id and
 * kind, same authored contents, as classic's `contentsHash`), mapped to the
 * image the old engine holds: the host loads it as the new ROM blob, so a
 * written byte survives the reload (classic carries `bytes` with the rest).
 * `images` are the old engine's current images by component id.
 */
export function eepromCarryImages(from: SimCircuit, to: SimCircuit, images: ReadonlyMap<string, Uint8Array>): Map<string, Uint8Array> {
  const out = new Map<string, Uint8Array>();
  for (const component of to.components) {
    if (!isEeprom(component.kind)) continue;
    const old = from.components.find((c) => c.id === component.id);
    const image = images.get(component.id);
    if (old && image && old.kind === component.kind && authoredContents(old) === authoredContents(component)) out.set(component.id, image);
  }
  return out;
}

/** Synthetic records (section anchors, ratings, thermal models, a 555's ladder) are no component of their own. */
function isComponent(id: string): boolean {
  return !/^(section_anchor|rating|thermal|ne555_ladder):/.test(id);
}

function netOf(nets: readonly Net[], componentId: string, pinId: string | undefined): Net | undefined {
  if (pinId === undefined) return undefined;
  return nets.find((n) => n.pins.some(([c, p]) => c === componentId && p === pinId));
}

/** A two-terminal part's net-pair key, as classic builds it, or none. */
function pairKey(s: CarrySource, componentId: string): { key: string; flipped: boolean } | undefined {
  const component = s.circuit.components.find((c) => c.id === componentId);
  if (!component || component.pins.length < 2) return undefined;
  const n0 = netOf(s.compiled.nets, componentId, component.pins[0]?.id);
  const n1 = netOf(s.compiled.nets, componentId, component.pins[1]?.id);
  return n0 && n1 ? netPairKey(n0, n1, componentId) : undefined;
}

/**
 * Moves `records` (taken off the engine that ran `from`) onto `to`'s devices,
 * sorted by device then family: what `to`'s load seeds before its settle.
 */
export function mapCarry(records: readonly CarryRecord[], from: CarrySource, to: CarrySource): CarryRecord[] {
  const newIndex = new Map<string, number>();
  to.compiled.devices.forEach((d, i) => {
    if (isComponent(d.componentId)) newIndex.set(d.componentId, i);
  });
  const componentOf = (s: CarrySource, id: string) => s.circuit.components.find((c) => c.id === id);
  const out: CarryRecord[] = [];

  // Capacitors and inductors carried by fingerprint, for new ones no id matched.
  const capByPair = new Map<string, number>();
  const indByPair = new Map<string, number>();
  for (const r of records) {
    if (r.version !== CARRY_VERSION) continue;
    const old = from.compiled.devices[r.device];
    const byPair = r.family === CARRY_FAMILY.capacitor && old?.kind === "capacitor" ? capByPair : r.family === CARRY_FAMILY.inductor && old?.kind === "inductor" ? indByPair : undefined;
    if (!old || !byPair) continue;
    const k = pairKey(from, old.componentId);
    if (k) byPair.set(k.key, k.flipped ? -r.values[0]! : r.values[0]!);
  }
  const carriedById = new Set<string>();
  // A crystal is several device records under one id (compile/magnetics.ts): each carries onto the record at its own place.
  const recordsOf = (s: CarrySource, id: string) => s.compiled.devices.flatMap((d, i) => (d.componentId === id ? [i] : []));
  // So is an MCU board (the board, then its rails' parts, each with its own slow record): by id alone they would
  // all land on the last record, the board's token on a rail and the rails' records on one device twice. Only a
  // board maps by place; every other kind keeps the id's last record (newIndex), as before boards carried.
  const placesOf = (s: CarrySource) => {
    const m = new Map<string, number[]>();
    s.compiled.devices.forEach((d, i) => {
      const list = m.get(d.componentId);
      if (list) list.push(i);
      else m.set(d.componentId, [i]);
    });
    return m;
  };
  const fromPlaces = placesOf(from);
  const toPlaces = placesOf(to);

  for (const r of records) {
    if (!KNOWN.has(r.family) || r.version !== CARRY_VERSION) continue;
    const old = from.compiled.devices[r.device];
    if (!old || !isComponent(old.componentId)) continue;
    const id = old.componentId;
    let at: number | undefined;
    if (!MCU_BOARD_KINDS.has(old.kind)) at = newIndex.get(id);
    else if (r.family === CARRY_FAMILY.board) {
      // The board record is the id's first (compileBoardKind writes it before the rails); a usb_power toggle adds or
      // drops rail records after it, so the count of records says nothing about where the board is.
      at = toPlaces.get(id)?.[0];
    } else if (old.boardPtcFuse) {
      // The Uno's F1 is compiled with USB on and off, and classic keeps its state by the board's id across a toggle
      // (cooling at I = 0 while unplugged): onto the new program's F1, wherever the toggle put it (W4AVR-27).
      at = toPlaces.get(id)?.find((i) => to.compiled.devices[i]!.boardPtcFuse);
    } else {
      // A rail's part onto the record at its own place, while the rails are the same; a toggle starts them cold.
      const places = fromPlaces.get(id)!;
      const newPlaces = toPlaces.get(id);
      at = newPlaces?.length === places.length ? newPlaces[places.indexOf(r.device)] : undefined;
    }
    const next = at === undefined ? undefined : to.compiled.devices[at];
    if (at === undefined || !next) continue;
    const sameKind = next.kind === old.kind;
    if (old.kind === "crystal") {
      const before = recordsOf(from, id);
      const after = recordsOf(to, id);
      const k = before.indexOf(r.device);
      if (sameKind && before.length === after.length && k >= 0 && (r.family === CARRY_FAMILY.capacitor || r.family === CARRY_FAMILY.inductor)) {
        out.push({ ...r, device: after[k]! });
      }
      continue;
    }
    switch (r.family) {
      case CARRY_FAMILY.capacitor:
        if (next.kind === "capacitor") {
          out.push({ ...r, device: at });
          carriedById.add(id);
        }
        break;
      case CARRY_FAMILY.ic:
        // An EEPROM only onto the same authored contents (classic's
        // `contentsHash`, SE:3260): the host then loads the old engine's
        // image as the new ROM blob (`eepromCarryImages`), which the core
        // checks by hash before seeding the write cycle.
        // A RAM likewise only onto the preload it was loaded from (classic's
        // load(), `ramStateHoldsPreload`): onto other contents it starts
        // from them, drivers included.
        if (
          sameKind &&
          (!isEeprom(old.kind) || authoredContents(componentOf(from, id)) === authoredContents(componentOf(to, id))) &&
          (!isRamKind(old.kind) || samePreload(componentOf(from, id), componentOf(to, id)))
        ) {
          out.push({ ...r, device: at });
        }
        break;
      case CARRY_FAMILY.inductor:
        if (next.kind === "inductor") {
          out.push({ ...r, device: at });
          carriedById.add(id);
        }
        break;
      case CARRY_FAMILY.latch:
      case CARRY_FAMILY.sag:
      case CARRY_FAMILY.coupled:
      case CARRY_FAMILY.thermistor:
      // W4A2: a buzzer's or speaker's detector (`[coreKind, last, words]`), by id onto the same kind, as classic keeps
      // its `icState` by id; the core seeds it onto its own kind only.
      case CARRY_FAMILY.audio:
      // A kernel's record is `[coreKind, T, terminal voltages]` (N6 item 4):
      // onto edited params the core holds the voltages and derives the
      // charge from the new law, as a capacitor's `vc`; onto another catalog
      // model compiled to another core kind or terminal count the core loads
      // that part cold. So by id and host kind alone, whatever the params.
      case CARRY_FAMILY.kernelCharge:
      case CARRY_FAMILY.kernelRegime:
        if (sameKind) out.push({ ...r, device: at });
        break;
      case CARRY_FAMILY.battery: {
        const a = componentOf(from, id);
        const b = componentOf(to, id);
        if (sameKind && a && b && authoredBatteryCharge(a) === authoredBatteryCharge(b) && (a.catalogUid ?? null) === (b.catalogUid ?? null)) {
          out.push({ ...r, device: at });
        }
        break;
      }
      case CARRY_FAMILY.board: {
        const before = String(componentOf(from, id)?.params.hex ?? "");
        const after = String(componentOf(to, id)?.params.hex ?? "");
        if (sameKind && (after === before || after === "")) out.push({ ...r, device: at });
        break;
      }
      case CARRY_FAMILY.psu:
        if (next.kind === "bench_psu" && (to.compiled.benchPsuLimits.get(id) ?? 0) > 0) out.push({ ...r, device: at });
        break;
      case CARRY_FAMILY.slow: {
        if (!sameKind) break;
        const before = from.compiled.thermalDevices.get(id);
        const after = to.compiled.thermalDevices.get(id);
        const thermalCarries = before !== undefined && after !== undefined && before.catalogUid === after.catalogUid && before.profile.id === after.profile.id;
        const values = [...r.values];
        if (!thermalCarries) {
          values[SLOW_TEMPERATURE] = Number.NaN;
          values[SLOW_SHUTDOWN] = Number.NaN;
          values[SLOW_T_HOLD] = Number.NaN;
        }
        out.push({ ...r, device: at, values });
        break;
      }
    }
  }

  // The fingerprint fallback, for every new capacitor or inductor no id carried.
  to.compiled.devices.forEach((d, i) => {
    const pair = d.kind === "capacitor" ? ([capByPair, CARRY_FAMILY.capacitor] as const) : d.kind === "inductor" ? ([indByPair, CARRY_FAMILY.inductor] as const) : undefined;
    if (!pair || carriedById.has(d.componentId) || !isComponent(d.componentId)) return;
    const k = pairKey(to, d.componentId);
    if (!k) return;
    const v = pair[0].get(k.key);
    if (v !== undefined) out.push({ device: i, family: pair[1], version: CARRY_VERSION, values: [k.flipped ? -v : v] });
  });

  return out.sort((a, b) => a.device - b.device || a.family - b.family);
}
