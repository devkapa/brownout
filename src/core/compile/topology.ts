/**
 * The topology half of compilation: node numbering, and the per-pin OPEN/
 * OPEN_HIGH flags and floating-hash prefixes the v2 pin record carries
 * (core/README.md, "Program format, version 2" > the pin-record bullet).
 * None of this has any notion of which kinds are implemented — that lives in
 * compile/index.ts — so tests (and the equivalence harness) can compare node
 * building and open-pin topology against the classic engine even for
 * circuits that contain kinds the core does not implement yet.
 *
 * SimEngine.load() assigns `this.nets = buildNets(circuit)` with no
 * preprocessing, so calling the same function on the same circuit gives the
 * core the classic engine's exact net ids and order (this is unchanged from
 * W0 — core/README.md's "Nodes" bullet is the same rule in v2).
 */

import { buildNets, type Net } from "../../sim/engine/graph.js";
import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { IC_OPEN_HIGH_PINS } from "../../sim/engine/digital.js";
import { classifyOpenPins, openPinKey, type OpenPins } from "../../sim/engine/open-pins.js";
import { undrivenInputFamily } from "../../sim/engine/sim-engine.js";
import type { ProgramPinInput } from "../format.js";

/** `pinNode` map key: matches the `pk()` convention graph.ts uses internally to key a (component, pin) pair. */
export function corePinKey(componentId: string, pinId: string): string {
  return `${componentId}\u0000${pinId}`;
}

/**
 * Node numbering: node 0 is the datum (buildNets' "gnd" net when there is
 * one, otherwise a synthetic pinless datum), every other net is 1..N-1 in
 * buildNets order (core/README.md, "Nodes"; G1's no-source case keeps
 * classic's net ids exactly, since this is nothing but buildNets' own
 * output re-numbered).
 */
export interface CoreNodeBuild {
  /** Exactly `buildNets(circuit)` — same ids, same order as the classic engine's `nets`. */
  nets: Net[];
  nodeOfNet: ReadonlyMap<string, number>;
  /** Index by node number; `null` at index 0 when there is no "gnd" net (the synthetic datum has no net). */
  netIdOfNode: readonly (string | null)[];
  /** Key `${componentId}\u0000${pinId}` -> node number. Covers every pin of every component, including floating ones. */
  pinNode: ReadonlyMap<string, number>;
  /** `N` — one more than the number of non-"gnd" nets, since node 0 is always the datum. */
  nodeCount: number;
  /**
   * Internal solver nodes (W1h, spec 7.15): the crystal's motional midpoint `m`, keyed by the owning component's id
   * (a USB-powered Nano has a second one, VUSB, under `nanoVusbNodeKey`; a USB-powered Uno's second one sits between
   * its polyfuse F1 and the host and FET resistance, under `unoF1NodeKey`). They sit AFTER every net row, at `nodeCount`, `nodeCount + 1`, ... in
   * circuit order, so every net keeps classic's node number. They are not nets: `netIdOfNode` stops at `nodeCount`,
   * so no readout (`netV`, probes) can name one, and the section-anchor pass walks `nodeCount` only, so none can be
   * a section's anchor. Empty for a circuit with no crystal.
   */
  internalNodes: ReadonlyMap<string, number>;
  /** The program's node count: the nets plus the internal nodes. Equal to `nodeCount` when there are none. */
  programNodeCount: number;
}

/** The kinds that own an internal node (classic's `internalNodes` hook), in the same circuit order classic allocates them. */
const INTERNAL_NODE_KINDS: ReadonlySet<string> = new Set(["crystal", "opto_npn"]);

/** Whether `component` owns an internal node: a crystal, or a USB-powered board (compile/boards.ts). */
function hasInternalNode(component: SimCircuit["components"][number]): boolean {
  if (INTERNAL_NODE_KINDS.has(component.kind)) return true;
  return (component.kind === "arduino_uno" || component.kind === "arduino_nano" || component.kind === "raspberry_pi_pico") && Number(component.params.usb_power ?? 1) !== 0;
}

/** The kinds whose record carries a branch unknown as an internal node (W3R3, compile/regulators.ts; W3-X, compile/dcdc.ts). */
const REGULATOR_BRANCH_KINDS: ReadonlySet<string> = new Set(["linear_reg", "lm317", "dcdc_converter"]);

/** The key of a regulator's branch-unknown internal node, `x[k]` in amperes (W3R3). */
export function regulatorBranchNodeKey(componentId: string): string {
  return `${componentId}\u0000x`;
}

/** The key of a USB-powered Nano's second internal node, VUSB (compile/boards.ts): after its `m`, before the next part's. */
export function nanoVusbNodeKey(componentId: string): string {
  return `${componentId}\u0000vusb`;
}

/** The key of a USB-powered Uno's second internal node, between F1 and the host and FET resistance (compile/boards.ts). */
export function unoF1NodeKey(componentId: string): string {
  return `${componentId}\u0000f1`;
}

export function buildCoreNodes(circuit: SimCircuit): CoreNodeBuild {
  const nets = buildNets(circuit);
  const gndNet = nets.find((net) => net.id === "gnd");

  // Node 0 is always the datum. When buildNets produced a "gnd" net, that
  // net IS the datum; otherwise the datum is synthetic and no net maps to
  // it. Every other net gets 1..N-1 in buildNets order.
  const nodeOfNet = new Map<string, number>();
  const netIdOfNode: (string | null)[] = [gndNet ? gndNet.id : null];
  if (gndNet) nodeOfNet.set(gndNet.id, 0);

  for (const net of nets) {
    if (net === gndNet) continue;
    const node = netIdOfNode.length;
    nodeOfNet.set(net.id, node);
    netIdOfNode.push(net.id);
  }

  const pinNode = new Map<string, number>();
  for (const net of nets) {
    const node = nodeOfNet.get(net.id)!;
    for (const [componentId, pinId] of net.pins) {
      pinNode.set(corePinKey(componentId, pinId), node);
    }
  }

  // A component with fewer than two pins stamps nothing in classic, and the compiler declines it, so it gets no node.
  const internalNodes = new Map<string, number>();
  for (const component of circuit.components) {
    if (!hasInternalNode(component) || component.pins.length < 2) continue;
    if (internalNodes.has(component.id)) continue; // a duplicate id is declined (sources.ts), and shares the node
    internalNodes.set(component.id, netIdOfNode.length + internalNodes.size);
    if (component.kind === "arduino_nano") internalNodes.set(nanoVusbNodeKey(component.id), netIdOfNode.length + internalNodes.size);
    if (component.kind === "arduino_uno") internalNodes.set(unoF1NodeKey(component.id), netIdOfNode.length + internalNodes.size);
  }
  // W3R3: a linear regulator's branch unknown (classic's `x[k]` row, compile/regulators.ts), after every node above so
  // no crystal or board node moves. A part with a missing pin is declined by its compile and simply leaves its node unused.
  for (const component of circuit.components) {
    if (!REGULATOR_BRANCH_KINDS.has(component.kind) || component.pins.length < 2) continue;
    const key = regulatorBranchNodeKey(component.id);
    if (internalNodes.has(key)) continue;
    internalNodes.set(key, netIdOfNode.length + internalNodes.size);
  }

  return {
    nets,
    nodeOfNet,
    netIdOfNode,
    pinNode,
    nodeCount: netIdOfNode.length,
    internalNodes,
    programNodeCount: netIdOfNode.length + internalNodes.size,
  };
}

// ─── FNV-1a-32 (spec §1.5) ──────────────────────────────────────────────────

/** FNV-1a-32 basis, per spec §1.5 and core/README.md's pin-record bullet. */
export const FNV_OFFSET_BASIS = 0x811c9dc5;
const FNV_PRIME = 0x01000193;

/**
 * FNV-1a-32 over `input`'s UTF-16 code units, bit for bit identical to
 * classic's `hash32` (sim-engine.ts:1390-1397): basis `0x811c9dc5`, and per
 * unit `h ^= unit; h = Math.imul(h, 0x01000193) >>> 0`. `seed` lets a caller
 * continue hashing from an already-computed state — which is exactly what
 * `finishFloatingHash` below (and, on the wire, the Rust reader) does to
 * turn a `${componentId}:${pinId}:` PREFIX state into classic's full
 * `${componentId}:${pinId}:${bucket}` key.
 */
export function fnv1a32(input: string, seed: number = FNV_OFFSET_BASIS): number {
  let h = seed;
  for (let i = 0; i < input.length; i++) {
    h ^= input.charCodeAt(i);
    h = Math.imul(h, FNV_PRIME) >>> 0;
  }
  return h >>> 0;
}

/**
 * The pin record's `openHash`: the FNV-1a-32 state after hashing
 * `${componentId}:${pinId}:` — the prefix of classic's plain floating key,
 * stopping just short of the bucket digits (core/README.md's pin-record
 * bullet). Rust finishes the key by hashing the bucket's decimal digits
 * (ASCII, one unit each) onto this state at read time; the component and
 * pin id strings themselves never reach Rust.
 */
export function openPinHashPrefix(componentId: string, pinId: string): number {
  return fnv1a32(`${componentId}:${pinId}:`);
}

/**
 * The pin record's `deadHash`: same as `openPinHashPrefix`, but for the
 * dead-band key `${componentId}:${pinId}:undefined:${bucket}` (spec §1.5's
 * "a pin in the indeterminate band is keyed on the pin id with `:undefined`
 * appended, so it gets a coin flip independent of the open-pin key").
 */
export function deadBandHashPrefix(componentId: string, pinId: string): number {
  return fnv1a32(`${componentId}:${pinId}:undefined:`);
}

/**
 * Continues a prefix state (`openPinHashPrefix`/`deadBandHashPrefix`) by
 * hashing `bucket`'s plain decimal digits, exactly the way Rust finishes the
 * key on the wire (core/README.md's pin-record bullet) and classic's own
 * key string ends (spec §1.5: "the bucket as a JS integer string: plain
 * decimal, with no exponent below 1e21"). Not used by compileCircuit itself
 * — W1a has no floating-bucket kind yet — but this IS how
 * compile.test.ts's golden-vector test proves the prefix states above are
 * correct without needing a Rust build: it finishes the hash in TS and
 * checks the result against spec §1.5's golden vectors.
 */
export function finishFloatingHash(prefixState: number, bucket: number): number {
  return fnv1a32(String(bucket), prefixState);
}

// ─── Open-pin topology (spec §1.6) ──────────────────────────────────────────

/**
 * Every `${componentId}\u0000${pinId}` key that is OPEN, by classic's own
 * rule: the shared classification in sim-engine/open-pins.ts (a pin alone on
 * a net with no wire, or any pin of an undriven net of IC inputs), run with
 * the same input predicate classic runs it with (`undrivenInputFamily`).
 * The returned set also carries, for `buildPinRecord`, which open pins share
 * a floating key and which a TTL input on their net pulls HIGH.
 */
export function computeOpenPinKeys(circuit: SimCircuit, nets: readonly Net[]): ReadonlySet<string> {
  const byId = new Map(circuit.components.map((component) => [component.id, component]));
  const openPins = classifyOpenPins(circuit, nets, (componentId, pinId) => {
    const component = byId.get(componentId);
    return component ? undrivenInputFamily(component, pinId) : null;
  });
  const openKeys = new Set<string>();
  for (const key of openPins.open) {
    const [componentId, pinId] = key.split("\0") as [string, string];
    openKeys.add(corePinKey(componentId, pinId));
  }
  openPinExtras.set(openKeys, openPins);
  return openKeys;
}

/** computeOpenPinKeys's shared-key and pulled-HIGH facts, keyed by the set it returned. */
const openPinExtras = new WeakMap<ReadonlySet<string>, OpenPins>();

/**
 * Classic's `_isOpenPin(compId, pinId)` (sim-engine.ts:4934-4938): a pin with
 * no node entry at all is open (this never happens for a pin buildNets has
 * seen — every declared pin gets at least a floating singleton net — but is
 * kept here so this function is a complete mirror of classic's, not just the
 * common case), otherwise membership in `openKeys` decides it.
 */
export function isOpenPin(
  openKeys: ReadonlySet<string>,
  pinNode: ReadonlyMap<string, number>,
  componentId: string,
  pinId: string,
): boolean {
  const key = corePinKey(componentId, pinId);
  if (!pinNode.has(key)) return true;
  return openKeys.has(key);
}

/** Classic's `IC_OPEN_HIGH_PINS` membership test (spec §1.5), imported directly rather than mirrored — it is already exported. */
export function isOpenHighPin(kind: string, pinId: string): boolean {
  return IC_OPEN_HIGH_PINS[kind]?.has(pinId) ?? false;
}

/**
 * Assembles one pin's full v2 record (format.ts's `ProgramPinInput`) from
 * the node build, the open-pin key set, and the pin's owning kind/component/
 * pin id. Throws if `built` has no node for this pin — buildNets gives every
 * DECLARED pin a node (even a floating one gets a singleton net), so this
 * only fires on a compiler bug (asking for a pin the component doesn't
 * have), never on a fact about a well-formed circuit.
 */
export function buildPinRecord(
  built: CoreNodeBuild,
  openKeys: ReadonlySet<string>,
  kind: string,
  componentId: string,
  pinId: string,
): ProgramPinInput {
  const node = built.pinNode.get(corePinKey(componentId, pinId));
  if (node === undefined) {
    throw new Error(
      `buildPinRecord: pin ${componentId}.${pinId} has no node — buildNets should give every declared pin one`,
    );
  }
  const extras = openPinExtras.get(openKeys);
  const key = openPinKey(componentId, pinId);
  // A pin on a shared floating net hashes the net's representative pin's key.
  const shared = extras?.floatKey.get(key);
  return {
    node,
    open: isOpenPin(openKeys, built.pinNode, componentId, pinId),
    openHigh: isOpenHighPin(kind, pinId) || (extras?.pulledHigh.has(key) ?? false),
    openHash: shared ? openPinHashPrefix(shared[0], shared[1]) : openPinHashPrefix(componentId, pinId),
    deadHash: deadBandHashPrefix(componentId, pinId),
  };
}
