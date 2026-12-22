/**
 * Finds the transistors on a board that can switch each other over: loops in
 * which one transistor drives another and the drive comes back in step with
 * itself, as in a two-transistor blinker, a latch, a monostable or a Schmitt
 * trigger. SimEngine checks only these for a balance point no real circuit
 * rests at (SimEngine._isUnstableBalance), so a board without one does no
 * extra work at all.
 *
 * It reads the wiring, not the voltages. Naming a loop that cannot run away
 * never changes a result, because the check goes by the circuit's equations,
 * but it costs a factorization in every step in which its transistors all
 * conduct. Missing one leaves it as it was: resting on its balance point if
 * its halves match, or flipping late.
 */
import type { Net } from "./graph.js";

interface LoopComponent {
  id: string;
  kind: string;
  pins: ReadonlyArray<{ id: string }>;
}

/** Transistors, with pins in the order [collector, base, emitter] or [drain, gate, source]. */
export const TRANSISTOR_KINDS: ReadonlySet<string> = new Set(["bjt_npn", "bjt_pnp", "nmos", "pmos"]);

// Parts that pass a signal on without inverting it.
const COUPLING_KINDS: ReadonlySet<string> = new Set([
  "resistor", "resistor_array", "resistor_array_sip", "capacitor", "inductor", "ferrite_bead", "crystal",
  "potentiometer", "trimmer", "ldr", "thermistor", "fuse", "ptc_fuse",
  "led", "diode", "schottky_diode", "zener_diode", "tvs_diode",
  "switch", "push_button", "spdt_switch", "push_dpdt", "dip_switch",
  "buzzer", "speaker", "dc_motor",
]);

// A net one of these holds carries no signal from one transistor to another.
const SUPPLY_KINDS: ReadonlySet<string> = new Set([
  "voltage_source", "battery_pack", "bench_psu", "signal_gen", "pulse_source", "pulse_gen", "clock", "clock_gen",
  "linear_reg", "lm317", "dcdc_converter",
]);

// Parts in a row couple a pair too (a diode-and-resistor gate, a resistor
// either side of the capacitor), but only through nets with few pins on them.
// One with many is a supply line behind a switch or a resistor, which joins
// everything on the board to everything else.
const MAX_PARTS_BETWEEN = 3;
const MAX_PINS_BETWEEN_PARTS = 4;
/** The longest loop looked for, in transistors. */
const MAX_LOOP = 4;
/** Bounds the search from one transistor, on a board of many densely coupled ones. */
const MAX_VISITS = 2_000;

interface Input {
  transistor: number;
  net: string;
  /**
   * Nets this input drives, whether the transistor inverts on the way, and
   * whether it can amplify: to its collector it can, to its emitter it follows.
   */
  outputs: Array<{ net: string; inverts: boolean; gain: boolean }>;
}

/**
 * Every loop as the ids of its transistors (two or more). One that contains a
 * shorter loop is left out: the shorter one conducts whenever it does.
 */
export function findRegenerativeLoops(
  components: readonly LoopComponent[],
  nets: readonly Net[],
): string[][] {
  const transistors = components.filter((c) => TRANSISTOR_KINDS.has(c.kind) && c.pins.length >= 3);
  if (transistors.length < 2) return [];

  const netOfPin = new Map<string, string>();
  for (const net of nets) for (const [comp, pin] of net.pins) netOfPin.set(`${comp}\0${pin}`, net.id);
  const netOf = (c: LoopComponent, pin: number): string | undefined => netOfPin.get(`${c.id}\0${c.pins[pin]!.id}`);
  const kindOf = new Map(components.map((c) => [c.id, c.kind]));
  const held = new Set(["gnd"]);
  const pinsOnNet = new Map<string, number>();
  for (const net of nets) {
    pinsOnNet.set(net.id, net.pins.length);
    if (net.pins.some(([comp]) => SUPPLY_KINDS.has(kindOf.get(comp) ?? ""))) held.add(net.id);
  }
  // Many parts on an emitter's net make it a supply line behind a switch, a
  // fuse or a sense resistor, not a signal two transistors share.
  for (const c of transistors) {
    const emitter = netOf(c, 2);
    if (emitter !== undefined && (pinsOnNet.get(emitter) ?? 0) > MAX_PINS_BETWEEN_PARTS) held.add(emitter);
  }

  const neighbours = new Map<string, Set<string>>();
  for (const c of components) {
    if (!COUPLING_KINDS.has(c.kind)) continue;
    const joined = [...new Set(c.pins.map((_, pin) => netOf(c, pin)))].filter(
      (net): net is string => net !== undefined && !held.has(net),
    );
    for (const net of joined) {
      const others = neighbours.get(net) ?? new Set<string>();
      for (const other of joined) if (other !== net) others.add(other);
      neighbours.set(net, others);
    }
  }
  /** The net itself and those up to MAX_PARTS_BETWEEN parts away. */
  const reach = (from: string): Set<string> => {
    const reached = new Set([from]);
    let edge = [from];
    for (let parts = 1; parts <= MAX_PARTS_BETWEEN; parts++) {
      const passes = edge.filter((net) => net === from || (pinsOnNet.get(net) ?? 0) <= MAX_PINS_BETWEEN_PARTS);
      edge = passes.flatMap((net) => [...(neighbours.get(net) ?? [])]).filter((net) => !reached.has(net));
      for (const net of edge) reached.add(net);
    }
    return reached;
  };

  const inputs: Input[] = [];
  transistors.forEach((c, transistor) => {
    const [out, control, ref] = [netOf(c, 0), netOf(c, 1), netOf(c, 2)];
    const toOut = (inverts: boolean) => (out !== undefined && !held.has(out) ? [{ net: out, inverts, gain: true }] : []);
    if (control !== undefined && !held.has(control)) {
      const follower = ref !== undefined && !held.has(ref) ? [{ net: ref, inverts: false, gain: false }] : [];
      inputs.push({ transistor, net: control, outputs: [...toOut(true), ...follower] });
    }
    if (ref !== undefined && !held.has(ref)) inputs.push({ transistor, net: ref, outputs: toOut(false) });
  });
  const inputsOnNet = new Map<string, number[]>();
  inputs.forEach((input, i) => inputsOnNet.set(input.net, [...(inputsOnNet.get(input.net) ?? []), i]));
  const drives = inputs.map((input) =>
    input.outputs.flatMap(({ net, inverts, gain }) =>
      [...reach(net)]
        .flatMap((reached) => inputsOnNet.get(reached) ?? [])
        .filter((to) => inputs[to]!.transistor !== input.transistor)
        .map((to) => ({ to, inverts, gain })),
    ),
  );

  const loops: number[][] = [];
  let visits = 0;
  // Every loop is walked from its lowest-numbered transistor only.
  const walk = (start: number, at: number, path: number[], length: number, inverted: boolean, amplified: boolean): void => {
    for (const { to, inverts, gain } of drives[at]!) {
      if (++visits > MAX_VISITS) return;
      const inverting = inverted !== inverts;
      const amplifies = amplified || gain;
      if (path.length === length) {
        // Followers alone have a gain below one and hold any state.
        if (to === start && !inverting && amplifies && !loops.some((loop) => loop.every((t) => path.includes(t)))) {
          loops.push([...path]);
        }
        continue;
      }
      const next = inputs[to]!.transistor;
      if (next > path[0]! && !path.includes(next)) walk(start, to, [...path, next], length, inverting, amplifies);
    }
  };
  // Shorter loops first, so that a longer one containing one is left out.
  for (let length = 2; length <= MAX_LOOP; length++) {
    inputs.forEach((input, i) => {
      visits = 0;
      walk(i, i, [input.transistor], length, false, false);
    });
  }
  return loops.map((loop) => loop.sort((a, b) => a - b).map((t) => transistors[t]!.id));
}
