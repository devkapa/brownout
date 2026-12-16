/**
 * Which IC pins are open: nothing drives them. Built once per load from the
 * nets, and shared by the classic engine (`_isOpenPin` and the floating
 * reads) and the core compiler (the pin records' OPEN, OPEN_HIGH and open
 * hash), so the two engines agree by construction.
 *
 * A pin is open when either:
 *
 * 1. Its net holds pins of exactly one component and no circuit wire touches
 *    any of them (the original rule: a pin in mid-air, or alone on a
 *    breadboard strip, which adds no wire).
 * 2. Its net is undriven: every pin on it is an IC logic input. Nothing on
 *    the net can set its level (no output, no source, no resistor, capacitor
 *    or other part with a path to a defined node), so each input on it reads
 *    by its family exactly as a lone open pin does. Wires and breadboard
 *    strip contacts are passive copper and change nothing.
 *
 * On an undriven net with more than one input, the pins share one node:
 * - if any of them is bipolar TTL, its input current pulls the node up, so
 *   every CMOS input on it reads HIGH too (`pulledHigh`);
 * - otherwise the node floats, and every pin reads the same floating verdict
 *   from one shared key (`floatKey`, the net's smallest pin key).
 */
import type { Net } from "./graph.js";
import { isTtlFamily } from "./digital.js";

/** The inputs of the classification that need the part catalog. */
export interface OpenPinCircuit {
  readonly components: ReadonlyArray<{ readonly id: string }>;
  readonly wires: ReadonlyArray<{
    readonly from_component: string;
    readonly from_pin: string;
    readonly to_component: string;
    readonly to_pin: string;
  }>;
}

export interface OpenPins {
  /** `${componentId}\0${pinId}` of every open pin. */
  readonly open: ReadonlySet<string>;
  /** Open pins on a shared floating net: the [componentId, pinId] whose floating key they all read. */
  readonly floatKey: ReadonlyMap<string, readonly [string, string]>;
  /** Open non-TTL inputs that read HIGH because a TTL input on the same undriven net pulls it up. */
  readonly pulledHigh: ReadonlySet<string>;
}

export const openPinKey = (componentId: string, pinId: string): string => `${componentId}\0${pinId}`;

/**
 * `inputFamily(componentId, pinId)`: the catalog logic family when the pin is
 * an IC logic input that can never drive its net, else `null`.
 */
export function classifyOpenPins(
  circuit: OpenPinCircuit,
  nets: readonly Net[],
  inputFamily: (componentId: string, pinId: string) => string | null,
): OpenPins {
  const open = new Set<string>();
  const floatKey = new Map<string, readonly [string, string]>();
  const pulledHigh = new Set<string>();

  for (const net of nets) {
    if (net.pins.length === 0) continue;

    // Rule 2: an undriven net of IC inputs only.
    const families = net.pins.map(([c, p]) => inputFamily(c, p));
    if (families.every((f) => f !== null)) {
      for (const [c, p] of net.pins) open.add(openPinKey(c, p));
      if (net.pins.length > 1) {
        const ttlPull = families.some((f) => isTtlFamily(f!));
        let rep = net.pins[0]!;
        for (const pin of net.pins) if (openPinKey(pin[0], pin[1]) < openPinKey(rep[0], rep[1])) rep = pin;
        net.pins.forEach(([c, p], i) => {
          const key = openPinKey(c, p);
          if (ttlPull) {
            if (!isTtlFamily(families[i]!)) pulledHigh.add(key);
          } else {
            floatKey.set(key, [rep[0], rep[1]]);
          }
        });
      }
      continue;
    }

    // Rule 1: one package, no wire.
    const componentId = net.pins[0]![0];
    if (net.pins.some(([c]) => c !== componentId)) continue;
    const pinIds = new Set(net.pins.map(([, p]) => p));
    const wired = circuit.wires.some(
      (w) =>
        (w.from_component === componentId && pinIds.has(w.from_pin))
        || (w.to_component === componentId && pinIds.has(w.to_pin)),
    );
    if (!wired) for (const p of pinIds) open.add(openPinKey(componentId, p));
  }

  return { open, floatKey, pulledHigh };
}
