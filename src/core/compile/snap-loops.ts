/**
 * SNAPDECL1 (release blocker 19, interim): the core declines transistor loops it cannot switch over.
 *
 * Classic finds the transistors that drive each other round a loop (src/sim/engine/regenerative-loops.ts:66,
 * findRegenerativeLoops, from 56ce41a3) and, for those loops only, tests the balance point's stability and marches
 * through the snap-over (SimEngine._isUnstableBalance, _settleSwitching, _keepTransistorSides). The core has neither
 * remedy, so a symmetric latch rests on its balance point and a two-transistor blinker never starts, silently. Until
 * it does, a board with such a loop is declined here and runs on classic with this reason.
 *
 * Two tests, both on the wiring alone:
 * - classic's own: `findRegenerativeLoops(circuit.components, nets)` itself, imported, on the same `buildNets` nets
 *   classic's load passes it (sim-engine.ts:3367, :7442). Any loop it names is declined, so the two engines agree
 *   exactly on the boards classic treats.
 * - where classic's test does not reach: loops of three or more transistors whether or not they invert (a ring
 *   oscillator: classic's test leaves it out, regenerative-loops.test.ts "a ring of three inverters", yet ngspice 47
 *   oscillates a 1k/10k/100 nF ring at a 78 us period, matched or not; classic oscillates the unequal ring and rests
 *   on the balance point of the matched one, and the core rests on a DC point in both), loops
 *   longer than classic's MAX_LOOP (4), loops through JFETs (classic's TRANSISTOR_KINDS leaves them out), and any
 *   board on which the search runs out of its visit bound before finishing (classic's own bound can hide a loop
 *   there). Two-transistor loops that invert (negative feedback, classic's "two-stage amplifier with feedback") and
 *   follower-only loops stay on the core, as classic's test leaves them too.
 *
 * The coupling graph below is copied exactly from regenerative-loops.ts:24-50 and :70-134 (the sets, the held
 * nets, the reach and the drives), with the JFETs added to the transistor kinds; only the walk differs.
 */
import type { Net } from "../../sim/engine/graph.js";
import { findRegenerativeLoops } from "../../sim/engine/regenerative-loops.js";
import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { JFET_PIN_ORDER } from "./w3f.js";

type LoopComponent = Pick<SimCircuit["components"][number], "id" | "kind" | "pins">;

/** The reason a board with a loop is declined with. */
export const SNAP_LOOP_REASON = "topology:transistor-snap-loop";

// regenerative-loops.ts:24, plus the JFETs (pins reordered to [drain, gate, source] below).
const TRANSISTOR_KINDS: ReadonlySet<string> = new Set(["bjt_npn", "bjt_pnp", "nmos", "pmos", "njfet", "pjfet"]);
const JFET_KINDS: ReadonlySet<string> = new Set(["njfet", "pjfet"]);

// regenerative-loops.ts:27-33, exactly.
const COUPLING_KINDS: ReadonlySet<string> = new Set([
  "resistor", "resistor_array", "resistor_array_sip", "capacitor", "inductor", "ferrite_bead", "crystal",
  "potentiometer", "trimmer", "ldr", "thermistor", "fuse", "ptc_fuse",
  "led", "diode", "schottky_diode", "zener_diode", "tvs_diode",
  "switch", "push_button", "spdt_switch", "push_dpdt", "dip_switch",
  "buzzer", "speaker", "dc_motor",
]);

// regenerative-loops.ts:36-39, exactly.
const SUPPLY_KINDS: ReadonlySet<string> = new Set([
  "voltage_source", "battery_pack", "bench_psu", "signal_gen", "pulse_source", "pulse_gen", "clock", "clock_gen",
  "linear_reg", "lm317", "dcdc_converter",
]);

// regenerative-loops.ts:45-46, 50, exactly.
const MAX_PARTS_BETWEEN = 3;
const MAX_PINS_BETWEEN_PARTS = 4;
const MAX_VISITS = 2_000;

interface Input {
  transistor: number;
  net: string;
  outputs: Array<{ net: string; inverts: boolean; gain: boolean }>;
}

/** A JFET's pins in [drain, gate, source] order, as classic's code reads a MOSFET's; every other part as it is. */
function normalized(c: LoopComponent): LoopComponent {
  if (!JFET_KINDS.has(c.kind)) return c;
  const pins = JFET_PIN_ORDER.map((id) => c.pins.find((pin) => pin.id === id));
  return pins.every((pin) => pin !== undefined) ? { ...c, pins: pins as LoopComponent["pins"] } : c;
}

/**
 * The loop past classic's test, as transistor ids, or "search-bounded" when the walk ran out of visits before it
 * could say there is none; null when there is none.
 */
function findUncoveredLoop(components: readonly LoopComponent[], nets: readonly Net[]): string[] | "search-bounded" | null {
  // From here to `drives`: regenerative-loops.ts:70-134, exactly.
  const transistors = components.filter((c) => TRANSISTOR_KINDS.has(c.kind) && c.pins.length >= 3);
  if (transistors.length < 2) return null;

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

  // The walk: any length, either inversion; a loop counts when it amplifies and is not a two-transistor loop that
  // inverts (classic's test covers those, and leaves them out as holding themselves steady).
  let visits = 0;
  let bounded = false;
  let found: number[] | null = null;
  const walk = (start: number, at: number, path: number[], inverted: boolean, amplified: boolean): void => {
    for (const { to, inverts, gain } of drives[at]!) {
      if (found !== null || bounded) return;
      if (++visits > MAX_VISITS) {
        bounded = true;
        return;
      }
      const inverting = inverted !== inverts;
      const amplifies = amplified || gain;
      if (to === start) {
        if (amplifies && (path.length >= 3 || !inverting)) found = [...path];
        continue;
      }
      const next = inputs[to]!.transistor;
      // Every loop is walked from its lowest-numbered transistor only, as classic's.
      if (next > path[0]! && !path.includes(next)) walk(start, to, [...path, next], inverting, amplifies);
    }
  };
  for (let i = 0; i < inputs.length && found === null && !bounded; i++) {
    visits = 0;
    walk(i, i, [inputs[i]!.transistor], false, false);
  }
  if (found !== null) return (found as number[]).map((t) => transistors[t]!.id).sort();
  return bounded ? "search-bounded" : null;
}

/**
 * The decline reason for a board with a transistor loop the core cannot switch over, or null. Classic's own loops
 * first (`topology:transistor-snap-loop:<ids>`), then the ones past its test (`...:past-classic:<ids>`), then a search that
 * could not finish (`...:search-bounded`).
 */
export function snapLoopDecline(circuit: SimCircuit, nets: readonly Net[]): string | null {
  const classic = findRegenerativeLoops(circuit.components, nets);
  if (classic.length > 0) return `${SNAP_LOOP_REASON}:${classic[0]!.join("+")}`;
  const uncovered = findUncoveredLoop(circuit.components.map(normalized), nets);
  if (uncovered === null) return null;
  return uncovered === "search-bounded" ? `${SNAP_LOOP_REASON}:search-bounded` : `${SNAP_LOOP_REASON}:past-classic:${uncovered.join("+")}`;
}
